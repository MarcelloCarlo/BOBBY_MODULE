#include <Servo.h>
#include <Wire.h>
#include <avr/wdt.h>
#include <BobbyProtocol.h>
#include <VL53L4CD.h>

#define MOTOR_PIN 9
#define PWM1_PIN 5
#define PWM2_PIN 6
#define SHCP_PIN 2 // Clock displacement
#define EN_PIN 7   // Enable control
#define DATA_PIN 8 // Serial data
#define STCP_PIN 4 // Memory register clock
#define Trig_PIN 12
#define Echo_PIN 13
#define LEFT_LINE_TRACJING A2
#define CENTER_LINE_TRACJING A1
#define right_LINE_TRACJING A0
#define ANALOGUE_MIC A3
#define FLASH_LED_PIN 10 // D10/PB2; software PWM avoids Timer1 (Servo) and Timer2 output conflicts

const byte MIC_PIN = A3;
const byte AUDIO_PACKET_SAMPLES = 64;
const byte AUDIO_SYNC_1 = 0xA5;
const byte AUDIO_SYNC_2 = 0x5A;
const byte AUDIO_FRAME_SIZE = AUDIO_PACKET_SAMPLES + 4;
const uint32_t AUDIO_SAMPLE_RATE_HZ = 12048;
byte audioSequence = 0;
byte audioTxFrame[AUDIO_FRAME_SIZE];
byte audioTxIndex = 0;
byte audioTxLength = 0;
const byte AUDIO_BUFFER_FREE = 0;
const byte AUDIO_BUFFER_FILLING = 1;
const byte AUDIO_BUFFER_READY = 2;
volatile byte audioBuffers[2][AUDIO_PACKET_SAMPLES];
volatile byte audioBufferStates[2] = {AUDIO_BUFFER_FILLING, AUDIO_BUFFER_FREE};
volatile byte audioCurrentBuffer = 0;
volatile byte audioSampleIndex = 0;
volatile bool audioDroppingSamples = false;
volatile byte flashLedDuty = 0;
volatile byte flashLedAccumulator = 0;

Servo MOTORservo;

// Motor direction values, App protocol commands, LCD modes, and browser
// opcodes all come from the shared BobbyProtocol library so the ESP32 and
// Arduino sides cannot drift apart. These short aliases keep the sketch
// readable; the values themselves live in exactly one place.
constexpr uint8_t kDirForward = BobbyProtocol::kBobbyDirForward;
constexpr uint8_t kDirBackward = BobbyProtocol::kBobbyDirBackward;
constexpr uint8_t kDirTurnLeft = BobbyProtocol::kBobbyDirTurnLeft;
constexpr uint8_t kDirTurnRight = BobbyProtocol::kBobbyDirTurnRight;
constexpr uint8_t kDirTopLeft = BobbyProtocol::kBobbyDirTopLeft;
constexpr uint8_t kDirBottomLeft = BobbyProtocol::kBobbyDirBottomLeft;
constexpr uint8_t kDirTopRight = BobbyProtocol::kBobbyDirTopRight;
constexpr uint8_t kDirBottomRight = BobbyProtocol::kBobbyDirBottomRight;
constexpr uint8_t kDirStop = BobbyProtocol::kBobbyDirStop;
constexpr uint8_t kDirContrarotate = BobbyProtocol::kBobbyDirContrarotate;
constexpr uint8_t kDirClockwise = BobbyProtocol::kBobbyDirClockwise;
constexpr uint8_t kDirSlideRight = BobbyProtocol::kBobbyDirSlideRight;
constexpr uint8_t kDirSlideLeft = BobbyProtocol::kBobbyDirSlideLeft;

constexpr uint8_t kCmdModel1 = BobbyProtocol::kBobbyCmdModel1;
constexpr uint8_t kCmdModel2 = BobbyProtocol::kBobbyCmdModel2;
constexpr uint8_t kCmdModel3 = BobbyProtocol::kBobbyCmdModel3;
constexpr uint8_t kCmdModel4 = BobbyProtocol::kBobbyCmdModel4;
constexpr uint8_t kCmdSpeed = BobbyProtocol::kBobbyCmdSpeed;
constexpr uint8_t kCmdServo = BobbyProtocol::kBobbyCmdServo;
constexpr uint8_t kCmdLcdMode = BobbyProtocol::kBobbyCmdLcdMode;
constexpr uint8_t kCmdLcdTextBegin = BobbyProtocol::kBobbyCmdLcdTextBegin;
constexpr uint8_t kCmdLcdTextChar = BobbyProtocol::kBobbyCmdLcdTextChar;
constexpr uint8_t kCmdLcdTextEnd = BobbyProtocol::kBobbyCmdLcdTextEnd;
constexpr uint8_t kCmdFlash = BobbyProtocol::kBobbyCmdFlash;
constexpr uint8_t kCmdUltrasonic = BobbyProtocol::kBobbyCmdUltrasonic;
constexpr uint8_t kCmdToFDistance = BobbyProtocol::kBobbyCmdToFDistance;
constexpr uint8_t kCmdTofStatus = BobbyProtocol::kBobbyCmdTofStatus;
constexpr uint8_t kCmdI2cScan = BobbyProtocol::kBobbyCmdI2cScan;
constexpr uint8_t kCmdSpeedEcho = BobbyProtocol::kBobbyCmdSpeedEcho;
constexpr uint8_t kCmdMotorGroup = BobbyProtocol::kBobbyCmdMotorGroup;
constexpr uint8_t kI2cLcdPresent = BobbyProtocol::kBobbyI2cLcdPresent;
constexpr uint8_t kI2cTofPresent = BobbyProtocol::kBobbyI2cTofPresent;
constexpr uint8_t kTofAbsent = BobbyProtocol::kBobbyTofAbsent;
constexpr uint8_t kTofReady = BobbyProtocol::kBobbyTofReady;
constexpr uint8_t kTofTimingOut = BobbyProtocol::kBobbyTofTimingOut;
constexpr uint8_t kLcdModeWifi = BobbyProtocol::kBobbyLcdModeWifi;
constexpr uint8_t kLcdModeRobot = BobbyProtocol::kBobbyLcdModeRobot;
constexpr uint8_t kLcdModeText = BobbyProtocol::kBobbyLcdModeText;

constexpr uint8_t kBobbyBrowserModel1Ctrl = BobbyProtocol::kBobbyBrowserModel1Ctrl;
constexpr uint8_t kBobbyBrowserServo = BobbyProtocol::kBobbyBrowserServo;
constexpr uint8_t kBobbyBrowserModel1 = BobbyProtocol::kBobbyBrowserModel1;
constexpr uint8_t kBobbyBrowserModel4 = BobbyProtocol::kBobbyBrowserModel4;
constexpr uint8_t kBobbyBrowserLed = BobbyProtocol::kBobbyBrowserLed;
constexpr uint8_t kBobbyBrowserModel2 = BobbyProtocol::kBobbyBrowserModel2;
constexpr uint8_t kBobbyBrowserModel3 = BobbyProtocol::kBobbyBrowserModel3;
constexpr uint8_t kBobbyBrowserMotorMove = BobbyProtocol::kBobbyBrowserMotorMove;
constexpr uint8_t kBobbyBrowserSpeed = BobbyProtocol::kBobbyBrowserSpeed;

const byte LCD_ADDRESS = 0x27;
const byte TOF_ADDRESS = 0x29;

// Hardware I2C pins on the Uno. Named so i2cBusRecover() can bit-bang them.
const byte SDA_PIN = A4;
const byte SCL_PIN = A5;

// Variables
int Left_Tra_Value;
int Center_Tra_Value;
int Right_Tra_Value;
int Black_Line = 400;
int speeds = 250;
int leftDistance = 0;
int middleDistance = 0;
int rightDistance = 0;

uint16_t angle = 90;
byte model_var = 0;
byte val = 0;
byte device = 0;
int UT_distance = 0;
int OA_mark = 0;
byte active_source = 0; // 1 = App, 2 = Browser
byte lcdDisplayMode = kLcdModeRobot;
char lcdStatusText[33] = "";
char lcdTextBuffer[33] = "";
byte lcdTextLength = 0;
bool lcdTextReceiving = false;
char lcdLastLine1[17] = "";
char lcdLastLine2[17] = "";
unsigned long lastLcdRefreshMillis = 0;
const unsigned long LCD_REFRESH_INTERVAL_MS = 250;
unsigned long lastUltrasonicSendMillis = 0;
const unsigned long ULTRASONIC_SEND_INTERVAL_MS = 500;

// VL53L4CD time-of-flight sensor (VL53LDK breakout). Shares the LCD's I2C bus
// on A4/A5 at address 0x29, so no extra pins are needed. It is the PRIMARY
// distance sensor: unlike the HC-SR04 it never returns an ambiguous "no echo",
// because it measures reflected light rather than sound.
//
// The previous module was a VL53L0X (GY-530). The VL53LDK is a VL53L4CD — same
// I2C address and wiring, but a different chip, different model ID (0xEBAA at
// 0x010F vs 0xEE at 0xC0) and a different library. They are not interchangeable.
VL53L4CD tofSensor;
bool tofReady = false;
byte tofStatus = kTofAbsent;
byte tofTimeoutStreak = 0;
unsigned long lastTofStatusSendMillis = 0;
const unsigned long TOF_STATUS_INTERVAL_MS = 2000;
unsigned long lastTofSendMillis = 0;
const unsigned long TOF_SEND_INTERVAL_MS = 200;
const uint16_t TOF_MAX_VALID_MM = 1300; // VL53L4CD reliable range indoors

// Motor speed echo. The speed lives in RAM and reverts to the compile-time
// default on a brownout reset, which is faster than the ESP32's session
// boundary. Reporting it every 2 s lets the ESP32 expose the live value on
// /status, so the runner can detect a revert and re-apply the desired speed
// within seconds instead of waiting for the next session.
unsigned long lastSpeedEchoMillis = 0;
const unsigned long SPEED_ECHO_INTERVAL_MS = 2000;

// I2C bus health.
//
// i2cBusRecover() used to be called only from initTofWithRetry() at startup, so
// a bus that wedged while running stayed wedged until the board was reset. That
// is exactly what /status showed: i2cScan 0 (neither the LCD at 0x27 nor the
// ToF at 0x29 answering), a blank LCD and tofStatus 0.
//
// A wedged bus is recoverable in software. A slave interrupted mid-byte holds
// SDA low, and clocking SCL nine times makes it release. The TWI reset that
// setWireTimeout() performs does not help here: it resets the AVR's own
// peripheral, not the slave holding the line.
byte i2cFailStreak = 0;
const byte I2C_FAIL_STREAK_LIMIT = 3; // 3 probes at 2 s = 6 s of nothing
unsigned long lastI2cRecoveryMillis = 0;
const unsigned long I2C_RECOVERY_COOLDOWN_MS = 5000;

// Whether the LCD answered the last probe, so a reappearance can be detected
// and the display re-initialised rather than merely repainted.
bool lcdWasPresent = true;

// Browser Protocol Parsing Variables
char buffer[52];
unsigned char prevc = 0;
bool isStart = false;
byte dataLen = 0, index_a = 0;
// Pending group mask for the two-packet kBobbyCmdMotorGroup sequence.
// Zero means "no mask waiting", which is also the idle state.
byte pendingGroupMask = 0;

void lcdWriteNibble(byte nibble, bool data)
{
  byte output = (nibble << 4) | 0x08 | (data ? 0x01 : 0x00);
  Wire.beginTransmission(LCD_ADDRESS);
  Wire.write(output | 0x04);
  Wire.write(output & (byte)~0x04);
  Wire.endTransmission();
}

void lcdSend(byte value, bool data)
{
  byte control = 0x08 | (data ? 0x01 : 0x00);
  byte upper = (value & 0xF0) | control;
  byte lower = ((value << 4) & 0xF0) | control;
  Wire.beginTransmission(LCD_ADDRESS);
  Wire.write(upper | 0x04);
  Wire.write(upper & (byte)~0x04);
  Wire.write(lower | 0x04);
  Wire.write(lower & (byte)~0x04);
  Wire.endTransmission();
}

void lcdCommand(byte command)
{
  lcdSend(command, false);
  if (command == 0x01 || command == 0x02)
  {
    delay(2);
  }
}

void lcdSetCursor(byte column, byte row)
{
  lcdCommand((row == 0 ? 0x80 : 0xC0) + column);
}

void lcdInitialize()
{
  delay(50);
  lcdWriteNibble(0x03, false);
  delay(5);
  lcdWriteNibble(0x03, false);
  delayMicroseconds(150);
  lcdWriteNibble(0x03, false);
  lcdWriteNibble(0x02, false);
  lcdCommand(0x28);
  lcdCommand(0x0C);
  lcdCommand(0x06);
  lcdCommand(0x01);
}

void lcdRender(const char *text)
{
  char line1[17];
  char line2[17];
  byte index = 0;

  while (index < 16 && text[index] != '\0')
  {
    line1[index] = text[index];
    index++;
  }
  while (index < 16)
  {
    line1[index++] = ' ';
  }
  line1[16] = '\0';

  index = 0;
  while (index < 16 && text[index + 16] != '\0')
  {
    line2[index] = text[index + 16];
    index++;
  }
  while (index < 16)
  {
    line2[index++] = ' ';
  }
  line2[16] = '\0';

  for (byte row = 0; row < 2; row++)
  {
    char *line = row == 0 ? line1 : line2;
    char *lastLine = row == 0 ? lcdLastLine1 : lcdLastLine2;
    byte column = 0;
    while (column < 16)
    {
      if (line[column] == lastLine[column])
      {
        column++;
        continue;
      }
      lcdSetCursor(column, row);
      while (column < 16 && line[column] != lastLine[column])
      {
        lcdSend(line[column], true);
        lastLine[column] = line[column];
        column++;
      }
    }
  }
}

void refreshLcdDisplay()
{
  char displayText[33] = "";
  if (lcdDisplayMode == kLcdModeRobot)
  {
    const char *modeName = "Manual";
    if (model_var == 1)
      modeName = "Obstacle Avoidance";
    else if (model_var == 2)
      modeName = "Follow";
    else if (model_var == 3)
      modeName = "Line Track";
    else if (model_var == 4)
      modeName = "Servo";
    snprintf(displayText, sizeof(displayText), "Drive Mode: %s", modeName);
  }
  else if (lcdDisplayMode == kLcdModeWifi)
  {
    snprintf(displayText, sizeof(displayText), "%s", lcdStatusText[0] ? lcdStatusText : "Fetching WiFi info");
  }
  else
  {
    snprintf(displayText, sizeof(displayText), "%s", lcdStatusText);
  }
  lcdRender(displayText);
}

// Called from the main loop on every pass. The I2C repaint is blocking, so
// rate-limit it; lcdRender() already skips unchanged characters.
void serviceLcdRefresh()
{
  const unsigned long now = millis();
  if (now - lastLcdRefreshMillis < LCD_REFRESH_INTERVAL_MS)
  {
    return;
  }
  lastLcdRefreshMillis = now;
  refreshLcdDisplay();
}

bool handleLcdPacket(byte model, byte value)
{
  if (model == kCmdLcdMode)
  {
    if (value == kLcdModeWifi || value == kLcdModeRobot || value == kLcdModeText)
    {
      lcdDisplayMode = value;
      // Do NOT clear lcdStatusText here. The ESP32 sends the mode packet
      // before every text update, so clearing it blanked both LCD lines for
      // the duration of the transfer and made the display flicker on every
      // AI update. The incoming text overwrites the buffer anyway, and
      // lcdRender() space-pads both lines, so stale characters cannot
      // survive a shorter message.
      refreshLcdDisplay();
    }
    return true;
  }
  if (model == kCmdLcdTextBegin)
  {
    lcdTextLength = 0;
    lcdTextBuffer[0] = '\0';
    lcdTextReceiving = true;
    return true;
  }
  if (model == kCmdLcdTextChar)
  {
    if (lcdTextReceiving && value == '\n' && lcdTextLength <= 16)
    {
      while (lcdTextLength < 16)
      {
        lcdTextBuffer[lcdTextLength++] = ' ';
      }
      lcdTextBuffer[lcdTextLength] = '\0';
    }
    else if (lcdTextReceiving && value >= 32 && value <= 126 && lcdTextLength < 32)
    {
      lcdTextBuffer[lcdTextLength++] = (char)value;
      lcdTextBuffer[lcdTextLength] = '\0';
    }
    return true;
  }
  if (model == kCmdLcdTextEnd)
  {
    lcdTextReceiving = false;
    memcpy(lcdStatusText, lcdTextBuffer, lcdTextLength + 1);
    refreshLcdDisplay();
    return true;
  }
  return false;
}

void setup()
{
  Serial.setTimeout(10);
  Serial.begin(250000);

  // Enable I2C timeouts BEFORE Wire.begin().
  //
  // The AVR Wire library ships with twi_timeout_us = 0, which DISABLES timeout
  // checking entirely. Its internal loops are then unbounded:
  //
  //     while (TWI_READY != twi_state) { ... }
  //
  // If the bus is disturbed (a glitch, a slave holding SDA low, a hot-plugged
  // sensor) the Arduino spins in that loop forever. The whole sketch stops:
  // no motor commands, no telemetry, no audio. The ESP32 keeps running and
  // keeps serving HTTP, so from the outside the robot looks alive but is
  // completely unresponsive.
  //
  // This was observed after ~42 minutes of continuous running: both distance
  // sensors went stale within 129 ms of each other and never recovered, and
  // the motors stopped responding. Both sensors share this bus, so a single
  // bus hang explains both at once.
  //
  // 25 ms is far longer than any legitimate transfer here (the VL53L4CD needs
  // ~50 ms for a *measurement*, but each I2C transaction is sub-millisecond),
  // so this cannot false-trigger. reset_on_timeout re-initialises the TWI
  // hardware so the bus recovers instead of staying wedged.
  Wire.setWireTimeout(25000, true);

  Wire.begin();
  lcdInitialize();

  MOTORservo.attach(MOTOR_PIN);

  pinMode(SHCP_PIN, OUTPUT);
  pinMode(EN_PIN, OUTPUT);
  pinMode(DATA_PIN, OUTPUT);
  pinMode(STCP_PIN, OUTPUT);
  pinMode(PWM1_PIN, OUTPUT);
  pinMode(PWM2_PIN, OUTPUT);

  pinMode(Trig_PIN, OUTPUT);
  pinMode(Echo_PIN, INPUT);

  pinMode(LEFT_LINE_TRACJING, INPUT);
  pinMode(CENTER_LINE_TRACJING, INPUT);
  pinMode(right_LINE_TRACJING, INPUT);

  pinMode(ANALOGUE_MIC, INPUT);

  pinMode(FLASH_LED_PIN, OUTPUT);
  digitalWrite(FLASH_LED_PIN, LOW);

  MOTORservo.write(angle);
  Motor(kDirStop, 0);

  // VL53L4CD time-of-flight sensor on the shared I2C bus (address 0x29).
  // If it is absent or XSHUT is held low the robot still runs, just without
  // the primary distance sensor.
  //
  // The timing budget is deliberately generous (50 ms). A shorter budget
  // produced alternating timeouts because the LCD shares this I2C bus and
  // occasionally collides with a measurement.
  //
  // Scan the bus BEFORE init() so a failure can be attributed. init() returns
  // false for several unrelated reasons (no device, XSHUT low, wrong power,
  // address collision) and the caller cannot tell them apart. Knowing whether
  // anything answers at 0x29 splits the problem in half:
  //   - 0x29 present  -> the chip is alive, so init() failed for another
  //                      reason (XSHUT, timing, or a library mismatch)
  //   - 0x29 absent   -> wiring or power, not software
  //
  // The result is reported continuously by sendTofStatus(), which re-probes
  // both addresses every 2 s, so nothing needs to be cached here.
  tofSensor.setTimeout(500);
  if (initTofWithRetry())
  {
    tofSensor.setRangeTiming(50, 0); // 50 ms budget, continuous
    tofSensor.startContinuous();
    tofReady = true;
    tofStatus = kTofReady;
  }
  else
  {
    // init() failed. The usual causes, in order of likelihood:
    //   1. XSHUT is held low on the breakout (jumper it to 3.3V)
    //   2. SDA/SCL not connected, or swapped
    //   3. the module is not powered at all (VIN accepts 2.6-5.5V, so 5V is
    //      fine; check that VIN and GND are actually connected)
    //   4. address 0x29 collides with something else on the bus
    tofStatus = kTofAbsent;
  }
  sendTofStatus();

  refreshLcdDisplay();
  setupMicSampler();

  // Last-resort watchdog. The I2C timeout above should prevent the bus from
  // wedging, but if anything else ever blocks the main loop for 8 seconds the
  // robot is useless anyway (no motors, no telemetry), so a reset is strictly
  // better than hanging until someone power-cycles it.
  wdt_enable(WDTO_8S);
}

void loop()
{
  wdt_reset();

  RXpack_func();
  serviceAudioSerial();
  sendUltrasonicTelemetry();
  sendTofTelemetry();

  // Resend the ToF health flag periodically. The setup() send can be lost if
  // the ESP32 is still booting, and a one-shot would leave /status reporting
  // 255 ("never reported") forever.
  if (millis() - lastTofStatusSendMillis >= TOF_STATUS_INTERVAL_MS)
  {
    sendTofStatus();
  }

  // Echo the motor speed so the ESP32 can detect a brownout revert. The
  // speed lives in RAM and resets to the compile-time default on power loss;
  // without this the runner cannot tell until the next session boundary.
  if (millis() - lastSpeedEchoMillis >= SPEED_ECHO_INTERVAL_MS)
  {
    lastSpeedEchoMillis = millis();
    byte speedPacket[4] = {0xAB, kCmdSpeedEcho, (byte)speeds, 0xFF};
    Serial.write(speedPacket, sizeof(speedPacket));
  }

  switch (model_var)
  {
  case 0:
    if (active_source == 1)
    {
      model1_app_func(val);
    }
    else if (active_source == 2)
    {
      model1_browser_func(device, val);
    }
    else
    {
      Motor(kDirStop, 0);
    }
    break;
  case 1:
    model2_func(); // OA model
    break;
  case 2:
    model3_func(); // Follow model
    break;
  case 3:
    model4_func(); // Tracking model
    break;
  case 4:
    Servo_Move(); // App Servo mode
    break;
  }
}

// Mobile App Movement Handler
void model1_app_func(byte values)
{
  switch (values)
  {
  case kDirStop:
    Motor(kDirStop, 0);
    break;
  case kDirForward:
    Motor(kDirForward, speeds);
    break;
  case kDirBackward:
    Motor(kDirBackward, speeds);
    break;
  case kDirTurnLeft:
    Motor(kDirTurnLeft, speeds);
    break;
  case kDirTurnRight:
    Motor(kDirTurnRight, speeds);
    break;
  case kDirTopLeft:
    Motor(kDirTopLeft, speeds);
    break;
  case kDirTopRight:
    Motor(kDirTopRight, speeds);
    break;
  case kDirBottomLeft:
    Motor(kDirBottomLeft, speeds);
    break;
  case kDirBottomRight:
    Motor(kDirBottomRight, speeds);
    break;
  case kDirClockwise:
    Motor(kDirClockwise, speeds);
    break;
  case kDirContrarotate:
    Motor(kDirContrarotate, speeds);
    break;
  case kDirSlideRight:
    Motor(kDirSlideRight, speeds);
    break;
  case kDirSlideLeft:
    Motor(kDirSlideLeft, speeds);
    break;
  default:
    Motor(kDirStop, 0);
    break;
  }
}

// Browser Movement / Device Handler
void model1_browser_func(byte dev, byte values)
{
  switch (dev)
  {
  case kBobbyBrowserMotorMove:
    switch (values)
    {
    case 0x00:
      Motor(kDirStop, 0);
      break;
    case 0x01:
      Motor(kDirForward, speeds);
      break;
    case 0x02:
      Motor(kDirBackward, speeds);
      break;
    case 0x03:
      Motor(kDirTurnLeft, speeds);
      break;
    case 0x04:
      Motor(kDirTurnRight, speeds);
      break;
    case 0x05:
      Motor(kDirTopLeft, speeds);
      break;
    case 0x07:
      Motor(kDirTopRight, speeds);
      break;
    case 0x06:
      Motor(kDirBottomLeft, speeds);
      break;
    case 0x08:
      Motor(kDirBottomRight, speeds);
      break;
    case 0x0A:
      Motor(kDirClockwise, speeds);
      break;
    case 0x09:
      Motor(kDirContrarotate, speeds);
      break;
    }
    break;
  case kBobbyBrowserServo:
    // Positional servo (MG90S): the value is an ANGLE in degrees, not a
    // speed. 90 is straight ahead, matching the models below which all call
    // MOTORservo.write(90) for centre.
    //
    // The clamp is 10..170 rather than 1..180 on purpose: an MG90S driven to
    // its mechanical stop stalls and draws stall current continuously, which
    // browns out the shared 5V rail. 10 degrees of margin at each end avoids
    // that without losing useful range.
    angle = values;
    if (angle > 170)
      angle = 170;
    if (angle < 10)
      angle = 10;
    MOTORservo.write(angle);
    break;
  case kBobbyBrowserSpeed:
    speeds = values;
    break;
  }
}

// Obstacle Avoidance (OA) Model
void model2_func()
{
  while (model_var == 1)
  {
    // This mode owns the main loop and never returns to loop(), so the
    // watchdog must be fed here or the board would reset every 8 seconds.
    wdt_reset();
    RXpack_func();
    middleDistance = SR04(Trig_PIN, Echo_PIN);
    if (middleDistance <= 15)
    {
      Motor(kDirStop, 0);
      delay(100);
      Motor(kDirBackward, speeds - 70);
      delay(100);
      Motor(kDirClockwise, speeds);
      delay(200);
      Motor(kDirStop, 0);
      delay(200);
      rightDistance = SR04(Trig_PIN, Echo_PIN);
      delay(200);
      if (rightDistance > 15)
      {
        continue;
      }
      else if (OA_mark == 0)
      {
        OA_mark++;
        continue;
      }
      Motor(kDirContrarotate, speeds);
      delay(600);
      Motor(kDirStop, 0);
      delay(200);
      leftDistance = SR04(Trig_PIN, Echo_PIN);
      delay(200);

      if (rightDistance > leftDistance)
      {
        Motor(kDirBackward, speeds - 70);
        delay(500);
        Motor(kDirClockwise, speeds);
        delay(500);
        OA_mark = 0;
        continue;
      }
      else if (rightDistance < leftDistance)
      {
        // Bounded: the original loop had no exit if the ultrasonic kept
        // reporting a close reading (an absorbing surface returns 255, but a
        // wall at a fixed distance can hold this below 25 indefinitely). With
        // the watchdog enabled an unbounded loop here would reset the board.
        uint16_t spinGuard = 0;
        while (leftDistance < 25 && spinGuard < 40)
        {
          wdt_reset();
          spinGuard++;
          Motor(kDirContrarotate, speeds);
          delay(200);
          Motor(kDirStop, 0);
          delay(200);
          leftDistance = SR04(Trig_PIN, Echo_PIN);
          delay(200);
        }
        Motor(kDirContrarotate, speeds);
        delay(100);
        OA_mark = 0;
        continue;
      }
    }
    else
    {
      Motor(kDirForward, speeds);
    }
  }
}

// Follow Model
void model3_func()
{
  MOTORservo.write(90);
  UT_distance = SR04(Trig_PIN, Echo_PIN);
  if (UT_distance < 15)
  {
    Motor(kDirBackward, speeds - 50);
  }
  else if (15 <= UT_distance && UT_distance <= 20)
  {
    Motor(kDirStop, 0);
  }
  else if (20 <= UT_distance && UT_distance <= 25)
  {
    Motor(kDirForward, speeds - 70);
  }
  else if (25 <= UT_distance && UT_distance <= 50)
  {
    Motor(kDirForward, speeds - 30);
  }
  else
  {
    Motor(kDirStop, 0);
  }
}

// Line Tracking Model
void model4_func()
{
  MOTORservo.write(90);
  Left_Tra_Value = analogRead(LEFT_LINE_TRACJING);
  Center_Tra_Value = analogRead(CENTER_LINE_TRACJING);
  Right_Tra_Value = analogRead(right_LINE_TRACJING);
  if (Left_Tra_Value > Black_Line && Center_Tra_Value <= Black_Line && Right_Tra_Value > Black_Line)
  {
    Motor(kDirForward, 180);
  }
  else if (Left_Tra_Value < Black_Line && Center_Tra_Value < Black_Line && Right_Tra_Value < Black_Line)
  {
    Motor(kDirForward, 130);
  }
  else if (Left_Tra_Value >= Black_Line && Center_Tra_Value >= Black_Line && Right_Tra_Value < Black_Line)
  {
    Motor(kDirClockwise, 220);
  }
  else if (Left_Tra_Value >= Black_Line && Center_Tra_Value < Black_Line && Right_Tra_Value < Black_Line)
  {
    Motor(kDirClockwise, 160);
  }
  else if (Left_Tra_Value < Black_Line && Center_Tra_Value < Black_Line && Right_Tra_Value >= Black_Line)
  {
    Motor(kDirContrarotate, 160);
  }
  else if (Left_Tra_Value < Black_Line && Center_Tra_Value >= Black_Line && Right_Tra_Value >= Black_Line)
  {
    Motor(kDirContrarotate, 220);
  }
  else if (Left_Tra_Value >= Black_Line && Center_Tra_Value >= Black_Line && Right_Tra_Value >= Black_Line)
  {
    Motor(kDirForward, 130);
  }
}

void Servo_Move()
{
  // Clamp before writing, not after: writing an out-of-range angle first and
  // then correcting the variable leaves the servo driven to the stop for one
  // cycle, which is exactly the stall condition the clamp exists to avoid.
  if (angle > 170)
    angle = 170;
  if (angle < 10)
    angle = 10;
  MOTORservo.write(angle);
  // delay(10);
}

void Motor(int Dir, int Speed)
{
  digitalWrite(EN_PIN, LOW);
  analogWrite(PWM1_PIN, Speed);
  analogWrite(PWM2_PIN, Speed);

  digitalWrite(STCP_PIN, LOW);
  shiftOut(DATA_PIN, SHCP_PIN, MSBFIRST, Dir);
  digitalWrite(STCP_PIN, HIGH);
}

// Per-motor-group speed. The 4-bit mask selects which groups the speed
// applies to (bit0 FL, bit1 FR, bit2 RL, bit3 RR); groups not in the mask
// keep their current speed.
//
// The hardware has two PWM channels: D5 drives the left side and D6 the
// right. So the four groups collapse to two speeds in practice — a mask
// naming any left group sets D5, any right group sets D6. The full 4-bit
// mask is kept so the protocol is already correct for a future board with
// four PWM channels.
//
// This is additive and does not touch the direction latch: the current
// direction byte stays whatever the last Motor() call set. Callers that want
// a direction change still use Motor(); this is for differential speed
// tricks (arc turns, drift compensation) on top of an established direction.
void MotorGroup(byte mask, int Speed)
{
  if (Speed < 0)
    Speed = 0;
  else if (Speed > 255)
    Speed = 255;

  digitalWrite(EN_PIN, LOW);

  // Left side: front-left (0x01) or rear-left (0x04).
  if (mask & 0x05)
  {
    analogWrite(PWM1_PIN, Speed);
  }

  // Right side: front-right (0x02) or rear-right (0x08).
  if (mask & 0x0A)
  {
    analogWrite(PWM2_PIN, Speed);
  }
}

// SR04 Ultrasonic Measurement (Based on the App version with timeout)[cite: 2]
float SR04(int Trig, int Echo)
{
  digitalWrite(Trig, LOW);
  delayMicroseconds(2);
  digitalWrite(Trig, HIGH);
  delayMicroseconds(10);
  digitalWrite(Trig, LOW);

  float distance = pulseIn(Echo, HIGH, 30000) / 58.00;
  delay(5);

  return distance == 0 ? 1000 : distance;
}

// Report the ultrasonic distance to the ESP32 so it can be exposed over HTTP.
// Sent as a normal 0xAB packet (kBobbyCmdUltrasonic) rather than raw text:
// the ESP32's serial parser is a byte state machine that only understands
// 0xAB-framed packets and 0xA5 0x5A audio frames, so a bare Serial.println()
// would corrupt the audio stream and be discarded.
void sendUltrasonicTelemetry()
{
  const unsigned long now = millis();
  if (now - lastUltrasonicSendMillis < ULTRASONIC_SEND_INTERVAL_MS)
  {
    return;
  }
  lastUltrasonicSendMillis = now;

  const float distance = SR04(Trig_PIN, Echo_PIN);
  // SR04() returns 1000 for "no echo"; clamp to the byte range.
  byte reported = (distance >= 255.0f) ? 255 : (byte)distance;

  byte packet[4] = {0xAB, kCmdUltrasonic, reported, 0xFF};
  Serial.write(packet, sizeof(packet));
}

// Report VL53L4CD health to the ESP32 so /status can distinguish "sensor absent"
// from "sensor present but timing out".
// from "sensor present but timing out".
//
// This is resent periodically rather than only on change. The first send
// happens in setup(), which can run before the ESP32 has finished booting and
// started its serial parser, so a one-shot send is easily lost. The packet is
// 4 bytes at 0.5 Hz, which is negligible next to the audio stream.
// ---------------------------------------------------------------------------
// I2C bus diagnostics
//
// A failed VL53L4CD init() is ambiguous: the library returns false for a missing
// device, a held-low XSHUT, wrong supply voltage, and address collisions alike.
// Probing the bus separates "nothing is there" (wiring/power) from "something
// is there but init still failed" (software/configuration).
//
// The probe runs every 2 s from sendTofStatus(), not once at startup, so the
// reported bitmask always reflects the bus as it is now. An address ACK check
// is a single byte on the wire with no register access, so it is effectively
// free next to the audio stream.
// ---------------------------------------------------------------------------

// Probe one address. Returns true if a device acknowledged.
bool i2cDevicePresent(byte address)
{
  Wire.beginTransmission(address);
  return Wire.endTransmission() == 0;
}

// Recover a wedged I2C bus by clocking SCL until the slave releases SDA.
//
// A slave that was interrupted mid-byte can hold SDA low forever, which makes
// every subsequent transfer fail. The standard recovery is to bit-bang up to
// nine clock pulses on SCL, then issue a STOP. This is the only way to clear
// that state without power-cycling the sensor.
//
// A4/A5 are the hardware I2C pins on the Uno, so they can be driven manually
// with digitalWrite/pinMode and handed back to Wire afterwards.
void i2cBusRecover()
{
  // Take manual control of both lines. INPUT_PULLUP on SDA lets us read it
  // while SCL is driven, which is what the recovery sequence needs.
  pinMode(SDA_PIN, INPUT_PULLUP);
  pinMode(SCL_PIN, OUTPUT);
  digitalWrite(SCL_PIN, HIGH);
  delayMicroseconds(5);

  // Clock SCL until the slave releases SDA.
  //
  // The early-exit on "SDA already high" was wrong for the runtime case. A
  // slave can hold SDA low only *between* transactions, and a probe that just
  // failed leaves the line released — so the check passed, recovery was
  // skipped, and the bus stayed wedged. Always clocking nine times is cheap
  // (about 90 us) and is the documented recovery for both cases.
  for (byte i = 0; i < 9; i++)
  {
    digitalWrite(SCL_PIN, LOW);
    delayMicroseconds(5);
    digitalWrite(SCL_PIN, HIGH);
    delayMicroseconds(5);
    if (digitalRead(SDA_PIN) == HIGH)
      break;
  }

  // Issue a STOP: SDA low while SCL high, then SDA high.
  pinMode(SDA_PIN, OUTPUT);
  digitalWrite(SDA_PIN, LOW);
  delayMicroseconds(5);
  digitalWrite(SCL_PIN, HIGH);
  delayMicroseconds(5);
  digitalWrite(SDA_PIN, HIGH);
  delayMicroseconds(5);

  pinMode(SCL_PIN, INPUT_PULLUP);
  pinMode(SDA_PIN, INPUT_PULLUP);

  // Hand the pins back to the hardware TWI peripheral. The bit-banging above
  // left the pins under manual control, and re-running begin() re-arms the
  // peripheral so the next Wire transaction starts from a known state.
  Wire.begin();

  // Re-apply the timeout: Wire.begin() does not clear it, but the TWI reset
  // path inside the library can, and losing it would let a future hang block
  // the main loop until the watchdog fires.
  Wire.setWireTimeout(25000, true);
}

// Bring up the VL53L4CD, retrying a few times.
//
// A single attempt is fragile for two reasons:
//   1. The VL53L4CD needs time after power-on before it answers. The Uno boots
//      faster than the module's own regulator settles, so the first probe can
//      land too early.
//   2. A slave left mid-byte by a previous reset can hold SDA low, which makes
//      every transfer fail until the bus is clocked free.
//
// Each attempt therefore recovers the bus first, then retries init().
bool initTofWithRetry()
{
  const byte attempts = 3;
  for (byte attempt = 1; attempt <= attempts; attempt++)
  {
    i2cBusRecover();
    if (tofSensor.init())
    {
      return true;
    }
    // Give the module time to finish powering up before the next attempt.
    delay(120);
  }
  return false;
}

void sendTofStatus()
{
  byte packet[4] = {0xAB, kCmdTofStatus, tofStatus, 0xFF};
  Serial.write(packet, sizeof(packet));

  // Probe every address live rather than reusing the setup() snapshot, so the
  // bitmask reflects the bus as it is now. An address ACK check is a single
  // byte on the wire with no register access, so doing it every 2 s is free.
  byte scan = 0;
  if (i2cDevicePresent(LCD_ADDRESS))
    scan |= kI2cLcdPresent;
  if (i2cDevicePresent(TOF_ADDRESS))
    scan |= kI2cTofPresent;

  // Runtime bus recovery.
  //
  // Nothing answered: the bus is wedged, not the sensors. A slave interrupted
  // mid-byte holds SDA low and every transfer fails until SCL is clocked free.
  // Without this the robot stayed blind until someone power-cycled it — the
  // LCD went blank and the ToF stopped, both from one stuck line.
  //
  // The streak requirement matters: a single failed probe is normal while the
  // LCD is mid-refresh, and recovering on that would add bus traffic for no
  // reason. Three consecutive failures (6 s) is unambiguous.
  if (scan == 0)
  {
    if (i2cFailStreak < 255)
      i2cFailStreak++;

    const unsigned long now = millis();
    if (i2cFailStreak >= I2C_FAIL_STREAK_LIMIT &&
        (lastI2cRecoveryMillis == 0 || now - lastI2cRecoveryMillis >= I2C_RECOVERY_COOLDOWN_MS))
    {
      lastI2cRecoveryMillis = now;
      i2cBusRecover();

      // The LCD's shadow buffer still holds what it *thinks* is on screen. If
      // the display lost power or was reset by the glitch, every character
      // matches and lcdRender() writes nothing, leaving it blank forever.
      // Clearing the shadow forces a full repaint on the next refresh.
      memset(lcdLastLine1, 0, sizeof(lcdLastLine1));
      memset(lcdLastLine2, 0, sizeof(lcdLastLine2));

      // Re-probe so this packet reports the bus as it is after recovery rather
      // than the stale failure that triggered it.
      scan = 0;
      if (i2cDevicePresent(LCD_ADDRESS))
        scan |= kI2cLcdPresent;
      if (i2cDevicePresent(TOF_ADDRESS))
        scan |= kI2cTofPresent;
    }
  }
  else
  {
    i2cFailStreak = 0;
  }

  // Keep tofReady in step with what the bus actually reports.
  //
  // This is deliberately outside the recovery block. The bus can come back on
  // its own — a slave that was holding SDA low may release it when its own
  // watchdog fires — and if re-arming only happened inside the recovery path
  // the sensor would stay dead until the next wedge.
  //
  // While tofReady is false, sendTofTelemetry() returns immediately, so a
  // missing sensor costs nothing in the main loop instead of burning the
  // library's 500 ms timeout on every pass.
  const bool tofPresent = (scan & kI2cTofPresent) != 0;
  if (!tofPresent)
  {
    tofReady = false;
    tofStatus = kTofAbsent;
  }
  else if (!tofReady)
  {
    // The chip answers but the library has no handle on it: either it was
    // never initialised, or a glitch reset it and lost the timing budget and
    // continuous-mode configuration. Re-arm it.
    if (tofSensor.init())
    {
      tofSensor.setRangeTiming(50, 0);
      tofSensor.startContinuous();
      tofReady = true;
      tofStatus = kTofReady;
      tofTimeoutStreak = 0;
      packet[2] = tofStatus;
      Serial.write(packet, sizeof(packet));
    }
  }

  // Re-initialise the LCD when it reappears.
  //
  // A repaint is not enough after a power glitch: the HD44780 comes back in
  // 8-bit mode and needs the 4-bit wake-up sequence, so writing characters to
  // it would produce garbage. lcdInitialize() also clears the display, so the
  // shadow buffers are reset to match.
  const bool lcdPresent = (scan & kI2cLcdPresent) != 0;
  if (lcdPresent && !lcdWasPresent)
  {
    lcdInitialize();
    memset(lcdLastLine1, 0, sizeof(lcdLastLine1));
    memset(lcdLastLine2, 0, sizeof(lcdLastLine2));
    lastLcdRefreshMillis = 0; // repaint on the next serviceLcdRefresh()
  }
  lcdWasPresent = lcdPresent;

  byte scanPacket[4] = {0xAB, kCmdI2cScan, scan, 0xFF};
  Serial.write(scanPacket, sizeof(scanPacket));

  lastTofStatusSendMillis = millis();
}

// Report the VL53L4CD distance to the ESP32. This is the primary sensor, so it
// is sent more often than the ultrasonic (5 Hz vs 2 Hz).
//
// The VL53L4CD reports range_status != 0 when a reading is unreliable (see
// UM2931 section 4.3), rather than a large sentinel value. Anything beyond
// TOF_MAX_VALID_MM is reported as 255 = "beyond range".
//
// A single timeout is not treated as "beyond range": the LCD shares this I2C
// bus and can occasionally collide with a measurement, so one retry is
// attempted before giving up. This removes the alternating 255/real pattern
// seen with a short timing budget.
void sendTofTelemetry()
{
  if (!tofReady)
  {
    return;
  }
  const unsigned long now = millis();
  if (now - lastTofSendMillis < TOF_SEND_INTERVAL_MS)
  {
    return;
  }
  lastTofSendMillis = now;

  uint16_t mm = tofSensor.read();
  bool timedOut = tofSensor.timeoutOccurred();

  // One retry on timeout: the bus may have been busy with the LCD.
  if (timedOut)
  {
    delay(2);
    mm = tofSensor.read();
    timedOut = tofSensor.timeoutOccurred();
  }

  // The VL53L4CD signals an unreliable reading via range_status, not a large
  // sentinel. Treat any non-zero status as invalid, same as a timeout.
  const bool badStatus = (tofSensor.ranging_data.range_status != 0);

  // Track persistent timeouts so /status can report a degraded sensor rather
  // than silently showing 255 forever.
  if (timedOut || badStatus)
  {
    if (tofTimeoutStreak < 255)
      tofTimeoutStreak++;
  }
  else
  {
    tofTimeoutStreak = 0;
  }
  const byte newStatus = (tofTimeoutStreak >= 10) ? kTofTimingOut : kTofReady;
  if (newStatus != tofStatus)
  {
    tofStatus = newStatus;
    sendTofStatus();
  }

  byte reported;
  if (timedOut || badStatus || mm > TOF_MAX_VALID_MM)
  {
    reported = 255; // beyond range or invalid
  }
  else
  {
    const uint16_t cm = mm / 10;
    reported = (cm > 254) ? 254 : (byte)cm;
  }

  byte packet[4] = {0xAB, kCmdToFDistance, reported, 0xFF};
  Serial.write(packet, sizeof(packet));
}

// Parse Browser Data Packet
void parseBrowserData()
{
  isStart = false;
  int action = buffer[9];
  device = buffer[10];
  val = buffer[12];
  active_source = 2;

  switch (action)
  {
  case kBobbyBrowserModel1Ctrl:
    model_var = 0;
    break;
  case kBobbyBrowserModel1:
    model_var = 0;
    Motor(kDirStop, 0);
    break;
  case kBobbyBrowserModel2:
    model_var = 1;
    break;
  case kBobbyBrowserModel3:
    model_var = 2;
    break;
  case kBobbyBrowserModel4:
    model_var = 3;
    break;
  default:
    break;
  }
}

// Dual-Protocol Serial Receiver Function (Cleanly separates App and Browser packets)
void RXpack_func()
{
  while (Serial.available() > 0)
  {
    // Check if the upcoming packet belongs to the Mobile App (starts with 0xAB)
    if (Serial.peek() == 0xAB)
    {
      if (Serial.available() >= 4)
      {
        byte appBuffer[4];
        Serial.readBytes(appBuffer, 4);
        if (appBuffer[0] == 0xAB && appBuffer[3] == 0xFF)
        {
          byte Model = appBuffer[1];
          byte packetValue = appBuffer[2];
          if (handleLcdPacket(Model, packetValue))
          {
            continue;
          }
          if (Model == kCmdFlash)
          {
            // Must be handled before the shared val/active_source assignment
            // below: a brightness value must never leak into the motor path.
            setFlashLed(packetValue);
            continue;
          }
          if (Model == kCmdMotorGroup)
          {
            // Per-motor-group speed. The 4-byte packet carries one value
            // byte, but the command needs two (mask + speed), so it arrives
            // as a pair: the first packet carries the group mask, the second
            // the speed. A pending mask with no speed yet does nothing; a
            // speed with no mask applies to no group. This keeps the frame
            // format unchanged for every other command.
            if (pendingGroupMask == 0)
            {
              pendingGroupMask = packetValue;
            }
            else
            {
              MotorGroup(pendingGroupMask, packetValue);
              pendingGroupMask = 0;
            }
            continue;
          }
          val = packetValue;
          active_source = 1;

          if (Model == kCmdSpeed)
          {
            speeds = val;
          }
          else if (Model == kCmdModel1)
          {
            model_var = 0;
          }
          else if (Model == kCmdModel2)
          {
            model_var = 1;
          }
          else if (Model == kCmdModel3)
          {
            model_var = 2;
          }
          else if (Model == kCmdModel4)
          {
            model_var = 3;
          }
          else if (Model == kCmdServo)
          {
            angle = val;
            model_var = 4;
          }
        }
      }
      else
      {
        break; // Wait for complete app packet bytes to arrive
      }
    }
    else
    {
      // Otherwise, process Browser protocol stream (State Machine)
      unsigned char c = Serial.read() & 0xff;
      if (c == 0x55 && isStart == false)
      {
        if (prevc == 0xff)
        {
          index_a = 1;
          isStart = true;
          buffer[0] = 0xff;
          buffer[1] = 0x55;
        }
      }
      else
      {
        prevc = c;
        if (isStart)
        {
          if (index_a == 2)
          {
            dataLen = c;
          }
          else if (index_a > 2)
          {
            dataLen--;
          }
          buffer[index_a] = c;
        }
      }
      index_a++;
      if (index_a > 120)
      {
        index_a = 0;
        isStart = false;
      }
      if (isStart && dataLen == 0 && index_a > 3)
      {
        isStart = false;
        parseBrowserData();
        index_a = 0;
      }
    }
  }
  serviceLcdRefresh();
}

// The Timer2 compare interrupt applies pulse-density PWM on D10. This keeps
// brightness control independent of the hardware timers used by Servo and
// the microphone sample clock.
void setFlashLed(byte duty)
{
  flashLedDuty = duty;
}

void setupMicSampler()
{
  cli();
  ADMUX = _BV(REFS0) | _BV(ADLAR) | (MIC_PIN - A0);
  ADCSRA = _BV(ADEN) | _BV(ADIE) | _BV(ADPS2) | _BV(ADPS1);
  DIDR0 |= _BV(ADC3D);

  // CTC mode keeps the microphone ADC trigger at 16 MHz / 8 / (165 + 1),
  // approximately 12.048 kHz. The same interrupt also drives software PWM
  // on exposed pin D10 without using Timer1 (Servo) or Timer2 output pins.
  TCCR2A = _BV(WGM21);
  TCCR2B = 0;
  TCNT2 = 0;
  OCR2A = 165;
  TIFR2 = _BV(OCF2A);
  TIMSK2 |= _BV(OCIE2A);
  TCCR2B = _BV(CS21);
  sei();
}

ISR(TIMER2_COMPA_vect)
{
  const byte duty = flashLedDuty;
  if (duty == 0)
  {
    PORTB &= ~_BV(PB2);
    flashLedAccumulator = 0;
  }
  else if (duty == 255)
  {
    PORTB |= _BV(PB2);
    flashLedAccumulator = 0;
  }
  else
  {
    const uint16_t accumulated = (uint16_t)flashLedAccumulator + duty;
    flashLedAccumulator = (byte)accumulated;
    if (accumulated > 255)
    {
      PORTB |= _BV(PB2);
    }
    else
    {
      PORTB &= ~_BV(PB2);
    }
  }

  if (!(ADCSRA & _BV(ADSC)))
  {
    ADCSRA |= _BV(ADSC);
  }
}

ISR(ADC_vect)
{
  if (audioDroppingSamples)
  {
    for (byte i = 0; i < 2; i++)
    {
      if (audioBufferStates[i] == AUDIO_BUFFER_FREE)
      {
        audioCurrentBuffer = i;
        audioBufferStates[i] = AUDIO_BUFFER_FILLING;
        audioSampleIndex = 0;
        audioDroppingSamples = false;
        break;
      }
    }
    if (audioDroppingSamples)
      return;
  }

  audioBuffers[audioCurrentBuffer][audioSampleIndex++] = ADCH;
  if (audioSampleIndex == AUDIO_PACKET_SAMPLES)
  {
    audioBufferStates[audioCurrentBuffer] = AUDIO_BUFFER_READY;
    byte nextBuffer = audioCurrentBuffer ^ 1;
    if (audioBufferStates[nextBuffer] == AUDIO_BUFFER_FREE)
    {
      audioCurrentBuffer = nextBuffer;
      audioBufferStates[nextBuffer] = AUDIO_BUFFER_FILLING;
      audioSampleIndex = 0;
    }
    else
    {
      audioDroppingSamples = true;
    }
  }
}

byte updateAudioCrc(byte crc, byte value)
{
  crc ^= value;
  for (byte bit = 0; bit < 8; bit++)
  {
    crc = (crc & 0x80) ? (byte)((crc << 1) ^ 0x07) : (byte)(crc << 1);
  }
  return crc;
}

void serviceAudioSerial()
{
  if (audioTxLength == 0)
  {
    byte readyBuffer = 0xFF;
    byte savedSreg = SREG;
    cli();
    for (byte i = 0; i < 2; i++)
    {
      if (audioBufferStates[i] == AUDIO_BUFFER_READY)
      {
        readyBuffer = i;
        audioBufferStates[i] = AUDIO_BUFFER_FREE;
        break;
      }
    }
    if (readyBuffer != 0xFF)
    {
      audioTxFrame[0] = AUDIO_SYNC_1;
      audioTxFrame[1] = AUDIO_SYNC_2;
      audioTxFrame[2] = audioSequence++;
      for (byte i = 0; i < AUDIO_PACKET_SAMPLES; i++)
      {
        audioTxFrame[i + 3] = audioBuffers[readyBuffer][i];
      }
    }
    SREG = savedSreg;

    if (readyBuffer == 0xFF)
      return;

    byte crc = updateAudioCrc(0, audioTxFrame[2]);
    for (byte i = 0; i < AUDIO_PACKET_SAMPLES; i++)
    {
      crc = updateAudioCrc(crc, audioTxFrame[i + 3]);
    }
    audioTxFrame[AUDIO_FRAME_SIZE - 1] = crc;
    audioTxIndex = 0;
    audioTxLength = AUDIO_FRAME_SIZE;
  }

  int available = Serial.availableForWrite();
  byte remaining = audioTxLength - audioTxIndex;
  byte count = available < remaining ? available : remaining;
  if (count == 0)
    return;

  Serial.write(audioTxFrame + audioTxIndex, count);
  audioTxIndex += count;
  if (audioTxIndex == audioTxLength)
  {
    audioTxIndex = 0;
    audioTxLength = 0;
  }
}
