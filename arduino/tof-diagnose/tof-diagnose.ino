// VL53LDK (VL53L4CD) standalone diagnostic
//
// Upload this to the Uno and watch the serial monitor at 9600 baud. It answers
// the question the robot firmware cannot: is the chip electrically present, and
// if so why does init() fail?
//
// WHY A SEPARATE SKETCH:
//   On the robot, a failed ToF init is tangled up with the motor driver, the
//   audio ISR and the serial link. Testing the sensor alone removes those
//   variables.
//
// KEEP THE LCD CONNECTED IF POSSIBLE:
//   The LCD at 0x27 is a free known-good reference. If 0x27 ACKs and 0x29 does
//   not, the Uno's A4/A5, the pull-ups and the bus are all proven working, so
//   the fault is isolated to the ToF's branch by elimination. That is stronger
//   evidence than testing the ToF alone.
//
// WIRING (VL53LDK -> Uno):
//   VIN  -> 5V       (the breakout has a regulator; 2.6-5.5V is fine)
//   GND  -> GND
//   SDA  -> A4
//   SCL  -> A5
//   XSHUT -> leave floating, or tie to 3.3V. Do NOT tie to GND.
//   GPIO1 -> leave floating (interrupt pin, not needed here)
//
//   The VL53LDK pin order is typically:
//     VIN  GND  SCL  SDA  XSHUT  GPIO1
//   Check the silkscreen — SCL comes BEFORE SDA on many ST breakouts. Wiring
//   by position instead of by label crosses them and produces exactly the
//   symptom this sketch is meant to diagnose.
//
// WHAT IT REPORTS:
//   The sketch re-scans continuously and prints only when the set of detected
//   devices changes, so wires can be swapped while it runs. On each change it
//   reports which of 0x27 / 0x29 answer, and if the ToF appears it runs the
//   full check: bus scan, model ID register, init(), and sample readings.
//
// NOTE: This is for the VL53LDK / VL53L4CD. The old GY-530 was a VL53L0X with
//   model ID 0xEE at register 0xC0. The VL53L4CD reports 0xEBAA at register
//   0x010F (16-bit). They use different libraries and are not interchangeable.

#include <Wire.h>
#include <VL53L4CD.h>

const uint8_t TOF_ADDRESS = 0x29;
const uint8_t LCD_ADDRESS = 0x27;

// VL53L4CD model ID: 0xEBAA at 16-bit register 0x010F
const uint16_t REG_MODEL_ID = 0x010F;
const uint16_t EXPECTED_MODEL_ID = 0xEBAA;

VL53L4CD sensor;

// Probe one address. Returns the Wire.endTransmission() code:
//   0 = ACK, 2 = NACK on address, 3 = NACK on data, 4 = other error
uint8_t probe(uint8_t address) {
  Wire.beginTransmission(address);
  return Wire.endTransmission();
}

void scanBus() {
  Serial.println(F("--- I2C bus scan ---"));
  uint8_t found = 0;
  for (uint8_t address = 1; address < 127; address++) {
    uint8_t result = probe(address);
    if (result == 0) {
      found++;
      Serial.print(F("  ACK at 0x"));
      if (address < 16) Serial.print('0');
      Serial.print(address, HEX);
      if (address == TOF_ADDRESS) Serial.print(F("   <- VL53L4CD default address"));
      if (address == LCD_ADDRESS) Serial.print(F("   <- typical LCD backpack"));
      Serial.println();
    }
  }
  if (found == 0) {
    Serial.println(F("  nothing responded"));
  }
  Serial.print(F("  devices found: "));
  Serial.println(found);
  Serial.println();
}

// Read a 16-bit register from the VL53L4CD (it uses 16-bit register addresses).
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

void checkModelId() {
  Serial.println(F("--- model ID check ---"));
  uint16_t id = 0;
  if (!readReg16(TOF_ADDRESS, REG_MODEL_ID, id)) {
    Serial.println(F("  could not read register 0x010F (no ACK)"));
    Serial.println();
    return;
  }
  Serial.print(F("  register 0x010F = 0x"));
  if (id < 0x1000) Serial.print('0');
  if (id < 0x100) Serial.print('0');
  if (id < 0x10) Serial.print('0');
  Serial.println(id, HEX);
  if (id == EXPECTED_MODEL_ID) {
    Serial.println(F("  MATCHES the VL53L4CD (0xEBAA)"));
  } else if (id == 0xEE) {
    Serial.println(F("  Got 0xEE - that is a VL53L0X, not a VL53L4CD."));
    Serial.println(F("  You have the old GY-530 module. Use the VL53L0X library."));
  } else {
    Serial.println(F("  does NOT match 0xEBAA - not a VL53L4CD, or the"));
    Serial.println(F("  read is corrupted by a wiring fault"));
  }
  Serial.println();
}

// Returns true if init() succeeded. Also takes sample readings on success.
bool tryInit() {
  Serial.println(F("--- library init() ---"));
  sensor.setTimeout(500);
  if (!sensor.init()) {
    Serial.println(F("  init() FAILED"));
    if (sensor.timeoutOccurred()) {
      Serial.println(F("  (timed out waiting for boot - check power)"));
    }
    Serial.println();
    return false;
  }

  Serial.println(F("  init() SUCCEEDED"));
  // Default timing: 50 ms budget, continuous. Good for diagnostics.
  sensor.startContinuous();
  Serial.println(F("  taking 5 readings..."));
  for (uint8_t i = 0; i < 5; i++) {
    uint16_t mm = sensor.read();
    Serial.print(F("    "));
    Serial.print(mm);
    Serial.print(F(" mm  status="));
    Serial.print(sensor.ranging_data.range_status);
    Serial.print(F("  signal="));
    Serial.print(sensor.ranging_data.signal_per_spad_kcps);
    Serial.print(F(" kcps/SPAD"));
    if (sensor.timeoutOccurred()) Serial.print(F("  (timeout)"));
    if (sensor.ranging_data.range_status != 0) {
      Serial.print(F("  [unreliable - see UM2931 section 4.3]"));
    }
    Serial.println();
    delay(200);
  }
  Serial.println();
  return true;
}

void printVerdict(bool tofAcked, bool modelOk, bool initOk) {
  Serial.println(F("=== VERDICT ==="));
  if (initOk) {
    Serial.println(F("The sensor works. If the robot still reports i2cScan=1,"));
    Serial.println(F("the fault is in the robot's wiring, not the module."));
  } else if (tofAcked && modelOk) {
    Serial.println(F("The chip answers and reports the right model ID, but"));
    Serial.println(F("init() fails. That points at the library or a timing"));
    Serial.println(F("problem, not the hardware. Check:"));
    Serial.println(F("  - VL53L4CD library is installed (not VL53L0X)"));
    Serial.println(F("  - No other device is holding the bus"));
  } else if (tofAcked) {
    Serial.println(F("Something answers at 0x29 but the model ID is wrong."));
    Serial.println(F("Either it is not a VL53L4CD, or SDA/SCL are marginal."));
    Serial.println(F("Check for a bad jumper wire."));
  } else {
    Serial.println(F("Nothing answers at 0x29. The chip is not reachable."));
    Serial.println(F("Check, in this order:"));
    Serial.println(F("  1. Module VIN should read ~5V to GND at its own pins."));
    Serial.println(F("     If 0V, the regulator or wiring is dead."));
    Serial.println(F("  2. Continuity from module SDA/SCL to A4/A5."));
    Serial.println(F("  3. XSHUT must NOT be tied to GND."));
    Serial.println(F("  4. Try different jumper wires - Dupont leads fail."));
    Serial.println(F("  5. Confirm this IS a VL53L4CD. The old GY-530 is a"));
    Serial.println(F("     VL53L0X and needs a different library."));
  }
  Serial.println();
}

void setup() {
  Serial.begin(9600);
  while (!Serial) { }

  Serial.println();
  Serial.println(F("=== VL53LDK / VL53L4CD DIAGNOSTIC ==="));
  Serial.println(F("For the VL53L4CD. If you have a GY-530 (VL53L0X),"));
  Serial.println(F("use the VL53L0X diagnostic instead."));
  Serial.println();

  Wire.begin();
  Wire.setWireTimeout(25000, true);

  Serial.println(F("Watching the bus. Swap wires now - the result appears live."));
  Serial.println(F("A change is reported the moment it is detected."));
  Serial.println();
}

// The sketch re-scans continuously rather than running once, so a wiring change
// can be made while it is running and the effect seen immediately. That matters
// for the swap test: unplug the LCD, plug the ToF into the same wires, and watch
// whether 0x29 appears without touching the board.
//
// The full report is printed only when the set of detected devices changes, so
// the serial output stays readable instead of scrolling.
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

  bool lcdAcked = (mask & 0x01) != 0;
  bool tofAcked = (mask & 0x02) != 0;

  Serial.print(F("  0x27 (LCD): "));
  Serial.println(lcdAcked ? F("ACK") : F("no response"));
  Serial.print(F("  0x29 (ToF): "));
  Serial.println(tofAcked ? F("ACK") : F("no response"));
  Serial.println();

  if (!tofAcked) {
    Serial.println(F("ToF still not reachable."));
    if (lcdAcked) {
      Serial.println(F("The LCD answers on the same pins, so A4/A5 and the"));
      Serial.println(F("pull-ups are fine. The fault is the ToF's own leads"));
      Serial.println(F("or the module itself."));
    } else {
      Serial.println(F("Nothing answers on the bus. The Uno itself is fine -"));
      Serial.println(F("it is running this sketch. Check the ToF's four wires:"));
      Serial.println(F("  VIN -> 5V, GND -> GND, SDA -> A4, SCL -> A5"));
      Serial.println(F("On many ST breakouts the pin order is"));
      Serial.println(F("  VIN  GND  SCL  SDA  XSHUT  GPIO1"));
      Serial.println(F("so SCL comes BEFORE SDA. Wiring by position instead"));
      Serial.println(F("of by label swaps them and gives exactly this result."));
    }
    Serial.println();
    return;
  }

  // The ToF is now answering, so run the full check.
  Serial.println(F("ToF is answering. Running the full check..."));
  Serial.println();
  scanBus();
  checkModelId();
  uint16_t id = 0;
  bool modelOk = readReg16(TOF_ADDRESS, REG_MODEL_ID, id) && (id == EXPECTED_MODEL_ID);
  bool initOk = tryInit();
  printVerdict(tofAcked, modelOk, initOk);
}
