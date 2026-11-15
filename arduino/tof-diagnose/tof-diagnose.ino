// ToF diagnostic — auto-detects VL53L0X (GY-530) and VL53L4CD (VL53LDK)
//
// Upload to the Uno, open serial monitor at 9600 baud. It answers:
//   is the chip electrically present, which chip is it, and why does init fail?
//
// WHY A SEPARATE SKETCH:
//   On the robot, a failed ToF init is tangled with the motor driver, audio
//   ISR and serial link. Testing the sensor alone removes those variables.
//
// KEEP THE LCD CONNECTED IF POSSIBLE:
//   The LCD at 0x27 is a known-good reference. If 0x27 ACKs and 0x29 does not,
//   the Uno's A4/A5, pull-ups and bus are proven working — fault is isolated
//   to the ToF's branch by elimination.
//
// WIRING (either module -> Uno):
//   VIN  -> 5V       (both breakouts have a regulator; 2.6-5.5V is fine)
//   GND  -> GND
//   SDA  -> A4
//   SCL  -> A5
//   XSHUT -> floating or 3.3V. Do NOT tie to GND.
//   GPIO1 -> floating (VL53LDK only, interrupt pin)
//
//   Pin order on most breakouts:
//     GY-530:  VIN  GND  SCL  SDA  XSHUT
//     VL53LDK: VIN  GND  SCL  SDA  XSHUT  GPIO1
//   SCL comes BEFORE SDA — wiring by position instead of label swaps them.
//
// WHAT IT REPORTS:
//   Re-scans continuously, prints only when detected devices change (so wires
//   can be swapped live). When the ToF appears: bus scan, model ID, chip
//   identification, init(), and live sample readings.

#include <Wire.h>
#include <VL53L0X.h>
#include <VL53L4CD.h>

// ---------------------------------------------------------------------------
// Addresses and model IDs
// ---------------------------------------------------------------------------
const uint8_t TOF_ADDRESS = 0x29;
const uint8_t LCD_ADDRESS = 0x27;

// VL53L0X: 8-bit register 0xC0, value 0xEE
const uint8_t REG_MODEL_L0X = 0xC0;
const uint8_t MODEL_L0X = 0xEE;

// VL53L4CD: 16-bit register 0x010F, value 0xEBAA
const uint16_t REG_MODEL_L4CD = 0x010F;
const uint16_t MODEL_L4CD = 0xEBAA;

enum ChipType : uint8_t {
  CHIP_NONE = 0,
  CHIP_VL53L0X = 1,
  CHIP_VL53L4CD = 2,
  CHIP_UNKNOWN = 3,
};

VL53L0X sensorL0X;
VL53L4CD sensorL4CD;

// ---------------------------------------------------------------------------
// I2C helpers
// ---------------------------------------------------------------------------
uint8_t probe(uint8_t address) {
  Wire.beginTransmission(address);
  return Wire.endTransmission();
}

void scanBus() {
  Serial.println(F("--- I2C bus scan ---"));
  uint8_t found = 0;
  for (uint8_t address = 1; address < 127; address++) {
    if (probe(address) == 0) {
      found++;
      Serial.print(F("  ACK at 0x"));
      if (address < 16) Serial.print('0');
      Serial.print(address, HEX);
      if (address == TOF_ADDRESS) Serial.print(F("   <- ToF default address"));
      if (address == LCD_ADDRESS) Serial.print(F("   <- LCD backpack"));
      Serial.println();
    }
  }
  if (found == 0) Serial.println(F("  nothing responded"));
  Serial.print(F("  devices found: "));
  Serial.println(found);
  Serial.println();
}

bool readReg8(uint8_t address, uint8_t reg, uint8_t &value) {
  Wire.beginTransmission(address);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(address, (uint8_t)1) != 1) return false;
  value = Wire.read();
  return true;
}

bool readReg16(uint8_t address, uint16_t reg, uint16_t &value) {
  Wire.beginTransmission(address);
  Wire.write((uint8_t)(reg >> 8));
  Wire.write((uint8_t)(reg & 0xFF));
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(address, (uint8_t)2) != 2) return false;
  value = (uint16_t)Wire.read() << 8;
  value |= Wire.read();
  return true;
}

// ---------------------------------------------------------------------------
// Chip identification
// ---------------------------------------------------------------------------
ChipType identifyChip() {
  Serial.println(F("--- chip identification ---"));

  uint16_t id16 = 0;
  bool ok16 = readReg16(TOF_ADDRESS, REG_MODEL_L4CD, id16);

  uint8_t id8 = 0;
  bool ok8 = readReg8(TOF_ADDRESS, REG_MODEL_L0X, id8);

  if (ok16) {
    Serial.print(F("  reg 0x010F (VL53L4CD) = 0x"));
    if (id16 < 0x1000) Serial.print('0');
    if (id16 < 0x100) Serial.print('0');
    if (id16 < 0x10) Serial.print('0');
    Serial.println(id16, HEX);
  } else {
    Serial.println(F("  reg 0x010F (VL53L4CD): no response"));
  }

  if (ok8) {
    Serial.print(F("  reg 0xC0   (VL53L0X)  = 0x"));
    if (id8 < 16) Serial.print('0');
    Serial.println(id8, HEX);
  } else {
    Serial.println(F("  reg 0xC0   (VL53L0X):  no response"));
  }

  ChipType chip = CHIP_UNKNOWN;
  if (ok16 && id16 == MODEL_L4CD) {
    Serial.println(F("  -> VL53L4CD / VL53LDK detected (0xEBAA)"));
    chip = CHIP_VL53L4CD;
  } else if (ok8 && id8 == MODEL_L0X) {
    Serial.println(F("  -> VL53L0X / GY-530 detected (0xEE)"));
    chip = CHIP_VL53L0X;
  } else if (ok16 || ok8) {
    Serial.println(F("  -> UNKNOWN chip (model ID matches neither)"));
    Serial.println(F("     Could be VL53L1X, VL53L3CX, or corrupted read."));
    chip = CHIP_UNKNOWN;
  } else {
    Serial.println(F("  -> Could not read either model ID register"));
    chip = CHIP_NONE;
  }
  Serial.println();
  return chip;
}

// ---------------------------------------------------------------------------
// Init + sample readings per chip
// ---------------------------------------------------------------------------
bool tryInitL0X() {
  Serial.println(F("--- VL53L0X init() ---"));
  sensorL0X.setTimeout(500);
  if (!sensorL0X.init()) {
    Serial.println(F("  init() FAILED"));
    if (sensorL0X.timeoutOccurred()) Serial.println(F("  (timeout - check power)"));
    Serial.println();
    return false;
  }
  Serial.println(F("  init() OK"));
  sensorL0X.setMeasurementTimingBudget(100000);
  sensorL0X.startContinuous(100);
  Serial.println(F("  5 readings:"));
  for (uint8_t i = 0; i < 5; i++) {
    uint16_t mm = sensorL0X.readRangeContinuousMillimeters();
    Serial.print(F("    "));
    Serial.print(mm);
    Serial.print(F(" mm"));
    if (sensorL0X.timeoutOccurred()) Serial.print(F("  (timeout)"));
    if (mm == 65535) Serial.print(F("  [out of range]"));
    Serial.println();
    delay(200);
  }
  Serial.println();
  return true;
}

bool tryInitL4CD() {
  Serial.println(F("--- VL53L4CD init() ---"));
  sensorL4CD.setTimeout(500);
  if (!sensorL4CD.init()) {
    Serial.println(F("  init() FAILED"));
    if (sensorL4CD.timeoutOccurred()) Serial.println(F("  (timeout waiting for boot - check power)"));
    Serial.println();
    return false;
  }
  Serial.println(F("  init() OK"));
  sensorL4CD.setRangeTiming(50, 0);
  sensorL4CD.startContinuous();
  Serial.println(F("  5 readings:"));
  for (uint8_t i = 0; i < 5; i++) {
    uint16_t mm = sensorL4CD.read();
    Serial.print(F("    "));
    Serial.print(mm);
    Serial.print(F(" mm  status="));
    Serial.print(sensorL4CD.ranging_data.range_status);
    Serial.print(F("  signal="));
    Serial.print(sensorL4CD.ranging_data.signal_per_spad_kcps);
    Serial.print(F(" kcps/SPAD"));
    if (sensorL4CD.timeoutOccurred()) Serial.print(F("  (timeout)"));
    if (sensorL4CD.ranging_data.range_status != 0) Serial.print(F("  [unreliable]"));
    Serial.println();
    delay(200);
  }
  Serial.println();
  return true;
}

// Continuous live readings after init succeeds.
void liveReadings(ChipType chip) {
  Serial.println(F("--- live readings (10s, reset to re-run) ---"));
  Serial.println(F("    Move your hand in front of the sensor."));
  Serial.println();

  unsigned long end = millis() + 10000;
  while (millis() < end) {
    uint16_t mm = 0;
    bool ok = true;
    uint8_t status = 0;

    if (chip == CHIP_VL53L0X) {
      mm = sensorL0X.readRangeContinuousMillimeters();
      ok = !sensorL0X.timeoutOccurred() && mm != 65535 && mm <= 2000;
    } else {
      mm = sensorL4CD.read();
      status = sensorL4CD.ranging_data.range_status;
      ok = !sensorL4CD.timeoutOccurred() && status == 0 && mm <= 1300;
    }

    uint8_t barLen = 0;
    if (ok) {
      uint16_t cm = mm / 10;
      barLen = (cm > 40) ? 40 : (uint8_t)cm;
    }

    Serial.print(ok ? F("  ") : F("  -- "));
    if (ok) {
      Serial.print(mm);
      Serial.print(F(" mm ("));
      Serial.print(mm / 10);
      Serial.print(F(" cm)"));
      if (chip == CHIP_VL53L4CD) {
        Serial.print(F("  status="));
        Serial.print(status);
      }
    } else {
      if (chip == CHIP_VL53L4CD && status != 0) {
        Serial.print(F("unreliable (status="));
        Serial.print(status);
        Serial.print(F(")"));
      } else {
        Serial.print(F("no reading"));
      }
    }

    Serial.print(F("  |"));
    for (uint8_t b = 0; b < barLen; b++) Serial.print('#');
    Serial.println();

    delay(300);
  }
  Serial.println();
  Serial.println(F("  Live readings done. Reset to re-run."));
  Serial.println();
}

// ---------------------------------------------------------------------------
// Verdict
// ---------------------------------------------------------------------------
void printVerdict(bool tofAcked, ChipType chip, bool initOk) {
  Serial.println(F("=== VERDICT ==="));
  if (initOk) {
    Serial.println(F("Sensor works. If robot still shows i2cScan=1,"));
    Serial.println(F("fault is robot wiring, not the module."));
  } else if (tofAcked && chip != CHIP_NONE && chip != CHIP_UNKNOWN) {
    Serial.print(F("Chip is "));
    Serial.println(chip == CHIP_VL53L0X ? F("VL53L0X") : F("VL53L4CD"));
    Serial.println(F("but init() failed. Check:"));
    Serial.println(F("  - Correct library for this chip"));
    Serial.println(F("  - No other device holding the bus"));
    Serial.println(F("  - Power stable at module pins"));
  } else if (tofAcked) {
    Serial.println(F("Something at 0x29 but ID matches neither chip."));
    Serial.println(F("Bad wire or wrong sensor type."));
  } else {
    Serial.println(F("Nothing at 0x29. Check:"));
    Serial.println(F("  1. VIN ~5V at module pins (0V = dead regulator)"));
    Serial.println(F("  2. SDA->A4, SCL->A5 continuity"));
    Serial.println(F("  3. XSHUT not tied to GND"));
    Serial.println(F("  4. Try different Dupont wires"));
  }
  Serial.println();
}

// ---------------------------------------------------------------------------
// Main
// ---------------------------------------------------------------------------
void setup() {
  Serial.begin(9600);
  while (!Serial) {}

  Serial.println();
  Serial.println(F("==========================================="));
  Serial.println(F("  ToF DIAGNOSTIC  (VL53L0X + VL53L4CD)"));
  Serial.println(F("==========================================="));
  Serial.println();

  Wire.begin();
  Wire.setWireTimeout(25000, true);

  Serial.println(F("Watching the bus — swap wires live, result appears instantly."));
  Serial.println();
}

void loop() {
  static uint8_t lastMask = 0xFF;
  static bool firstRun = true;

  uint8_t mask = 0;
  if (probe(LCD_ADDRESS) == 0) mask |= 0x01;
  if (probe(TOF_ADDRESS) == 0) mask |= 0x02;

  if (mask == lastMask && !firstRun) {
    delay(500);
    return;
  }
  lastMask = mask;
  firstRun = false;

  Serial.println();
  Serial.println(F("================ CHANGE DETECTED ================"));
  Serial.print(F("  0x27 (LCD): "));
  Serial.println((mask & 0x01) ? F("ACK") : F("no response"));
  Serial.print(F("  0x29 (ToF): "));
  Serial.println((mask & 0x02) ? F("ACK") : F("no response"));
  Serial.println();

  bool tofAcked = (mask & 0x02) != 0;
  bool lcdAcked = (mask & 0x01) != 0;

  if (!tofAcked) {
    Serial.println(F("ToF not reachable."));
    if (lcdAcked) {
      Serial.println(F("LCD on same pins works — A4/A5 + pull-ups are fine."));
      Serial.println(F("Fault is ToF's own leads or the module."));
    } else {
      Serial.println(F("Nothing on bus. Check ToF wiring:"));
      Serial.println(F("  VIN->5V GND->GND SDA->A4 SCL->A5"));
      Serial.println(F("  Pin order is often VIN GND SCL SDA XSHUT"));
      Serial.println(F("  (SCL before SDA — swapped = this exact symptom)"));
    }
    Serial.println();
    return;
  }

  Serial.println(F("ToF answering — running full check..."));
  Serial.println();
  scanBus();

  ChipType chip = identifyChip();

  bool initOk = false;
  if (chip == CHIP_VL53L0X) {
    initOk = tryInitL0X();
  } else if (chip == CHIP_VL53L4CD) {
    initOk = tryInitL4CD();
  } else {
    Serial.println(F("Skipping init() — chip type unknown."));
    Serial.println(F("Try both libraries manually if you know the model."));
    Serial.println();
  }

  printVerdict(tofAcked, chip, initOk);

  if (initOk) {
    liveReadings(chip);
  }
}
