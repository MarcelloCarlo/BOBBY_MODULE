#include "esp_camera.h"
#include <WiFi.h>
#include <string.h>
#include "esp_system.h"
#include "freertos/semphr.h"
#include "diagnostic_log.h"
#include <BobbyProtocol.h>

#define CAMERA_MODEL_AI_THINKER

// The UNO link is on UART0.
//
// On the S3-CAM, UART0 (GPIO43 TX / GPIO44 RX) is wired to the CH343 USB chip
// on the "TTL" port. Using it for the robot means the UNO shares those two pins
// with the USB bridge — exactly the situation on the old ESP32-CAM, and the
// reason WIRING.md warns to unplug the UNO's TX lead while flashing.
//
// The alternative was UART1 on GPIO14/21, which keeps both USB ports free for
// debugging while the robot runs. That costs two header pins and a second set
// of wires; the simpler UART0 wiring was preferred, accepting the unplug.
//
// Serial0 is named explicitly rather than using Serial, so the robot link stays
// on UART0 even if CDCOnBoot is later changed to route Serial to native USB.
// With CDCOnBoot=default they are the same port anyway.
HardwareSerial &robotSerial = Serial0;

// The S3-CAM's onboard LED is an addressable RGB NeoPixel on GPIO48, not a
// plain LED. GPIO4 is the camera's SIOD line here, so the old value would have
// broken the camera's I2C bus the moment ledcAttach() touched it.
extern int gpLed = 48;
// Last brightness written to the local LED when useArduinoLED is false. The
// S3-CAM's LED is a NeoPixel, so its state cannot be read back from hardware.
int lastLocalLedDuty = 0;
// extern is required so app_httpd.cpp can link to this (const defaults to
// internal linkage in C++). true = Arduino drives the flash LED, false = the
// ESP32-CAM onboard LED is used.
extern const bool useArduinoLED = true;

// Wifi
//
// Credentials live in secrets.h, which is gitignored. Copy secrets.example.h
// to secrets.h and fill in the real values. Both this sketch and
// CameraWebServer.cpp include it, so the credentials are defined once instead
// of being duplicated (and silently drifting) across two files.
#include "secrets.h"

const char *st_ssid = WIFI_STA_SSID;
const char *st_password = WIFI_STA_PASSWORD;
const char *host = WIFI_HOSTNAME;

unsigned long previousMillis = 0;
const long interval = 30000; // Check home Wi-Fi every 30 seconds
const int WIFI_WEAK_RSSI_DBM = -70;
const int WIFI_ROAM_IMPROVEMENT_DB = 5;
const uint32_t WIFI_WEAK_SIGNAL_DURATION_MS = 8000;
const uint32_t WIFI_ROAM_COOLDOWN_MS = 60000;
const uint32_t WIFI_ROAM_CONNECT_TIMEOUT_MS = 15000;
const bool wifiRoamingEnabled = true;
const int WIFI_QUALITY_WEAK_RSSI_DBM = -78;
const int WIFI_QUALITY_RECOVER_RSSI_DBM = -70;
const uint32_t WIFI_QUALITY_WEAK_HOLD_MS = 3000;
const uint32_t WIFI_QUALITY_RECOVERY_HOLD_MS = 15000;
const uint8_t WIFI_WEAK_JPEG_QUALITY = 40;

enum WifiRoamState : uint8_t
{
  WIFI_ROAM_IDLE,
  WIFI_ROAM_SCANNING,
  WIFI_ROAM_CONNECTING
};

WifiRoamState wifiRoamState = WIFI_ROAM_IDLE;
bool wifiConnectedReported = false;
uint32_t weakSignalSinceMillis = 0;
uint32_t lastRoamAttemptMillis = 0;
uint32_t roamConnectStartedMillis = 0;
bool wifiRoamCooldownStarted = false;
int scanStartRssi = -100;
int candidateRssi = -100;
int candidateChannel = 0;
uint8_t candidateBssid[6] = {};
uint32_t weakQualitySinceMillis = 0;
uint32_t strongQualitySinceMillis = 0;
uint32_t lastQualityApplyAttemptMillis = 0;
bool weakLinkQualityActive = false;
volatile bool adaptiveJpegQualityEnabled = true;
volatile uint8_t requestedJpegQuality = 12;
int appliedJpegQuality = 12;

// Audio frame: A5 5A, sequence, 64 unsigned samples, CRC-8/ATM over sequence and samples.
const uint8_t AUDIO_SYNC_1 = 0xA5;
const uint8_t AUDIO_SYNC_2 = 0x5A;
const size_t AUDIO_PACKET_SAMPLES = 64;
// Audio ring buffer.
//
// This was 8192 bytes, which is 680 ms of audio at 12048 Hz — far more backlog
// than live monitoring needs, and every byte in the ring is latency. 2048
// bytes is 170 ms, enough to absorb a network hiccup without adding a
// noticeable delay.
//
// The ring is drained by the audio server task as fast as the client accepts
// data, so it only fills when the network is slower than the sample rate. A
// smaller ring therefore bounds worst-case latency instead of hiding it.
const size_t AUDIO_RING_SIZE = 2048;

uint8_t audioPacket[AUDIO_PACKET_SAMPLES];
uint8_t audioRing[AUDIO_RING_SIZE];
size_t audioHead = 0;
size_t audioTail = 0;
portMUX_TYPE audioRingMux = portMUX_INITIALIZER_UNLOCKED;

// Whether an audio client is currently listening.
//
// The Arduino streams microphone frames continuously at 12048 Hz, which is
// 68 bytes per packet and about 12.8 kB/s — roughly half of the 250 kbaud
// serial link. When nobody is listening that bandwidth is pure waste, and it
// is the reason telemetry packets occasionally get dropped (the explorer
// counted 30 stale ultrasonic readings in a 10-minute run).
//
// The parser therefore discards audio payloads while this is false, which
// frees the whole link for telemetry and motor commands. It is set by
// audioServerTask when a client connects and cleared when it disconnects.
//
// volatile because it is written from the audio task and read from the loop
// task's serial parser.
volatile bool audioClientConnected = false;

enum AudioParserState : uint8_t
{
  AUDIO_WAIT_SYNC_1,
  AUDIO_WAIT_SYNC_2,
  AUDIO_READ_SEQUENCE,
  AUDIO_READ_SAMPLES,
  AUDIO_READ_CRC,
  // The Arduino also sends 0xAB-framed telemetry on the same link. These
  // states consume those packets so they never desynchronise the audio
  // parser or get mistaken for audio samples.
  TELEMETRY_READ_COMMAND,
  TELEMETRY_READ_VALUE,
  TELEMETRY_READ_END
};

AudioParserState audioParserState = AUDIO_WAIT_SYNC_1;
size_t audioSampleIndex = 0;
uint8_t audioCrc = 0;
uint8_t telemetryCommand = 0;
uint8_t telemetryValue = 0;

// LCD
const uint8_t LCD_MODE_WIFI = BobbyProtocol::kBobbyLcdModeWifi;
const uint8_t LCD_MODE_ROBOT = BobbyProtocol::kBobbyLcdModeRobot;
const uint8_t LCD_MODE_TEXT = BobbyProtocol::kBobbyLcdModeText;

const uint8_t APP_LCD_MODE = BobbyProtocol::kBobbyCmdLcdMode;
const uint8_t APP_LCD_TEXT_BEGIN = BobbyProtocol::kBobbyCmdLcdTextBegin;
const uint8_t APP_LCD_TEXT_CHAR = BobbyProtocol::kBobbyCmdLcdTextChar;
const uint8_t APP_LCD_TEXT_END = BobbyProtocol::kBobbyCmdLcdTextEnd;
const uint8_t APP_ULTRASONIC = BobbyProtocol::kBobbyCmdUltrasonic;
const uint8_t APP_TOF = BobbyProtocol::kBobbyCmdToFDistance;
const uint8_t APP_TOF_STATUS = BobbyProtocol::kBobbyCmdTofStatus;
const uint8_t APP_I2C_SCAN = BobbyProtocol::kBobbyCmdI2cScan;

// Latest ultrasonic distance reported by the Arduino, in cm. 255 means "no
// echo / out of range". Guarded by a critical section because the serial
// parser runs in the loop task while /status is served from the HTTP task.
portMUX_TYPE telemetryMux = portMUX_INITIALIZER_UNLOCKED;
volatile uint8_t ultrasonicDistanceCm = 255;
volatile uint32_t ultrasonicUpdatedMillis = 0;

// Latest VL53L0X time-of-flight distance, in cm. 255 means "beyond range".
// This is the PRIMARY distance sensor: it measures reflected light, so unlike
// the ultrasonic it never returns an ambiguous "no echo" for absorbing
// surfaces such as the rope scratching post or a pet's fur.
volatile uint8_t tofDistanceCm = 255;
volatile uint32_t tofUpdatedMillis = 0;

// VL53L0X health as reported by the Arduino: 0 = absent (init failed),
// 1 = ready, 2 = timing out. 255 = the Arduino has not reported yet, which
// means it is running firmware older than the status packet.
volatile uint8_t tofStatus = 255;

// I2C bus scan bitmask from the Arduino: bit 0 = LCD at 0x27 answered,
// bit 1 = VL53L0X at 0x29 answered. 255 = not reported yet.
volatile uint8_t i2cScan = 255;

uint8_t getI2cScan()
{
  portENTER_CRITICAL(&telemetryMux);
  const uint8_t value = i2cScan;
  portEXIT_CRITICAL(&telemetryMux);
  return value;
}

uint8_t getTofStatus()
{
  portENTER_CRITICAL(&telemetryMux);
  const uint8_t value = tofStatus;
  portEXIT_CRITICAL(&telemetryMux);
  return value;
}

uint8_t getUltrasonicDistanceCm()
{
  portENTER_CRITICAL(&telemetryMux);
  const uint8_t value = ultrasonicDistanceCm;
  portEXIT_CRITICAL(&telemetryMux);
  return value;
}

uint32_t getUltrasonicAgeMillis()
{
  portENTER_CRITICAL(&telemetryMux);
  const uint32_t updated = ultrasonicUpdatedMillis;
  portEXIT_CRITICAL(&telemetryMux);
  return updated == 0 ? 0xFFFFFFFFu : (millis() - updated);
}

uint8_t getTofDistanceCm()
{
  portENTER_CRITICAL(&telemetryMux);
  const uint8_t value = tofDistanceCm;
  portEXIT_CRITICAL(&telemetryMux);
  return value;
}

uint32_t getTofAgeMillis()
{
  portENTER_CRITICAL(&telemetryMux);
  const uint32_t updated = tofUpdatedMillis;
  portEXIT_CRITICAL(&telemetryMux);
  return updated == 0 ? 0xFFFFFFFFu : (millis() - updated);
}

volatile uint8_t lcdDisplayMode = LCD_MODE_TEXT;
SemaphoreHandle_t robotSerialMutex = NULL;
uint8_t lastLcdStatusMode = 0;
char lastLcdWifiStatus[40] = "";
uint32_t lastLcdLogSequence = 0;
uint32_t lastLcdLogPushMillis = 0;
// When true, free text from the web UI owns the display until something
// explicitly takes it back (the "logs" mode, or a mode change). Without this
// the AI's status text vanished after a timeout and was replaced by unrelated
// log lines, so the display looked like it had gone stale.
bool lcdUserTextHeld = false;
const uint32_t LCD_LOG_PUSH_INTERVAL_MS = 2000;

portMUX_TYPE manualMotionMux = portMUX_INITIALIZER_UNLOCKED;
bool manualMotionActive = false;
uint32_t lastManualMotionMillis = 0;
uint32_t manualMotionGeneration = 0;
const uint32_t MANUAL_MOTION_TIMEOUT_MS = 1200;

bool CameraWebServer_init();
bool startupReady = false;
RTC_NOINIT_ATTR uint32_t bootCountMagic;
RTC_NOINIT_ATTR uint32_t firmwareBootCount;
uint32_t firmwareResetReason = 0;

uint32_t getFirmwareBootCount()
{
  return firmwareBootCount;
}

uint32_t getFirmwareResetReason()
{
  return firmwareResetReason;
}

WiFiServer audioServer(82);

size_t readMicAudioSamples(uint8_t *destination, size_t maxSamples);
void audioServerTask(void *parameter);
void updateLcdStatus();
void sendRobotPacket(const uint8_t *data, size_t length);
bool setLcdDisplayMode(uint8_t mode);
bool sendLcdText(const char *text);
void noteLcdUserText();
bool resumeLcdLogFeed();
void setManualMotionLease(bool active);
void checkManualMotionTimeout(uint32_t currentMillis);
void serviceWifiRoaming(uint32_t currentMillis);
void serviceAdaptiveJpegQuality(uint32_t currentMillis);
void setRequestedJpegQuality(uint8_t quality);
void setAdaptiveJpegQualityEnabled(bool enabled);
bool getAdaptiveJpegQualityEnabled();
bool getWeakLinkQualityActive();
uint8_t getUltrasonicDistanceCm();
uint32_t getUltrasonicAgeMillis();
uint8_t getTofDistanceCm();
uint32_t getTofAgeMillis();

void setup()
{
  // UART0 carries the robot link at 250000 baud. Text diagnostics go to Wi-Fi
  // instead of Serial, because the UNO's packets share this port and would be
  // corrupted by log output.
  robotSerial.begin(250000);
  robotSerial.setDebugOutput(false);
  beginBobbyLogCapture();

  firmwareResetReason = (uint32_t)esp_reset_reason();
  if (bootCountMagic != 0x424F4242)
  {
    bootCountMagic = 0x424F4242;
    firmwareBootCount = 0;
  }
  firmwareBootCount++;

  bobbyLog("RUN ONCE: ---- BOBBY IS STARTING UP ----");
  bobbyLogf("Boot count: %lu, reset reason: %lu",
            (unsigned long)firmwareBootCount,
            (unsigned long)firmwareResetReason);

  robotSerialMutex = xSemaphoreCreateMutex();
  if (robotSerialMutex == NULL)
  {
    bobbyLog("Serial transmit mutex creation failed");
  }

  // The Arduino boots faster than the ESP32, so it is already listening by
  // the time this runs. Push the initial LCD mode so both sides agree even
  // after the Arduino was power-cycled on its own.
  if (setLcdDisplayMode(lcdDisplayMode))
  {
    bobbyLog("LCD mode synced at startup.");
  }

  if (!CameraWebServer_init())
  {
    bobbyLog("Startup aborted because camera/web initialization failed.");
    return;
  }
  sensor_t *initialCameraSensor = esp_camera_sensor_get();
  if (initialCameraSensor != NULL)
  {
    requestedJpegQuality = initialCameraSensor->status.quality;
    appliedJpegQuality = initialCameraSensor->status.quality;
  }
  else
  {
    bobbyLog("Camera initialized without a sensor handle; adaptive quality will retry.");
  }
  // The S3-CAM's onboard LED is an addressable RGB NeoPixel on GPIO48, not a
  // plain LED. ledcAttach() cannot drive it — it needs the RMT-based
  // neopixelWrite() from the core. The old ledcAttach(gpLed, ...) call would
  // also have been wrong on this board for a second reason: GPIO4 is the
  // camera's SIOD line, so attaching PWM to it breaks the camera's I2C bus.
  //
  // useArduinoLED is true, so the flash LED is driven by the Uno over the robot
  // link and this local LED is only used for the startup blink.

  audioServer.begin();
  BaseType_t audioTaskResult = xTaskCreate(audioServerTask, "audioServer", 4096, NULL, 1, NULL);
  if (audioTaskResult != pdPASS)
  {
    bobbyLog("Audio server task creation failed");
  }

  // Startup notifier: five green blinks on the NeoPixel.
  for (int i = 0; i < 5; i++)
  {
    neopixelWrite(gpLed, 0, 32, 0);
    delay(50);
    neopixelWrite(gpLed, 0, 0, 0);
    delay(50);
  }

  startupReady = true;
}

void loop()
{
  if (!startupReady)
  {
    delay(1000);
    return;
  }

  unsigned long currentMillis = millis();
  checkManualMotionTimeout(currentMillis);
  serviceWifiRoaming(currentMillis);
  serviceAdaptiveJpegQuality(currentMillis);
  receiveAudioPackets();
  updateLcdStatus();
}

void setRequestedJpegQuality(uint8_t quality)
{
  requestedJpegQuality = quality;
}

void setAdaptiveJpegQualityEnabled(bool enabled)
{
  if (adaptiveJpegQualityEnabled == enabled)
    return;
  adaptiveJpegQualityEnabled = enabled;
  bobbyLogf("Adaptive JPEG quality %s from the camera UI.",
            enabled ? "enabled" : "disabled");
}

bool getAdaptiveJpegQualityEnabled()
{
  return adaptiveJpegQualityEnabled;
}

bool getWeakLinkQualityActive()
{
  return weakLinkQualityActive;
}

void serviceAdaptiveJpegQuality(uint32_t currentMillis)
{
  if (!adaptiveJpegQualityEnabled)
  {
    weakQualitySinceMillis = 0;
    strongQualitySinceMillis = 0;
    if (weakLinkQualityActive)
    {
      weakLinkQualityActive = false;
      bobbyLog("Adaptive JPEG quality disabled; restoring requested quality.");
    }
  }
  else if (WiFi.status() == WL_CONNECTED)
  {
    const int currentRssi = WiFi.RSSI();
    if (!weakLinkQualityActive)
    {
      strongQualitySinceMillis = 0;
      if (currentRssi <= WIFI_QUALITY_WEAK_RSSI_DBM)
      {
        if (weakQualitySinceMillis == 0)
          weakQualitySinceMillis = currentMillis;
        else if ((uint32_t)(currentMillis - weakQualitySinceMillis) >= WIFI_QUALITY_WEAK_HOLD_MS)
        {
          weakLinkQualityActive = true;
          weakQualitySinceMillis = 0;
          bobbyLogf("Weak Wi-Fi RSSI %d dBm sustained; adaptive JPEG quality enabled.", currentRssi);
        }
      }
      else
      {
        weakQualitySinceMillis = 0;
      }
    }
    else
    {
      weakQualitySinceMillis = 0;
      if (currentRssi >= WIFI_QUALITY_RECOVER_RSSI_DBM)
      {
        if (strongQualitySinceMillis == 0)
          strongQualitySinceMillis = currentMillis;
        else if ((uint32_t)(currentMillis - strongQualitySinceMillis) >= WIFI_QUALITY_RECOVERY_HOLD_MS)
        {
          weakLinkQualityActive = false;
          strongQualitySinceMillis = 0;
          bobbyLogf("Wi-Fi RSSI recovered to %d dBm; restoring requested JPEG quality.", currentRssi);
        }
      }
      else
      {
        strongQualitySinceMillis = 0;
      }
    }
  }
  else
  {
    weakQualitySinceMillis = 0;
    strongQualitySinceMillis = 0;
  }

  const int requestedQuality = requestedJpegQuality;
  const int effectiveQuality = weakLinkQualityActive
                                   ? max(requestedQuality, (int)WIFI_WEAK_JPEG_QUALITY)
                                   : requestedQuality;
  if (effectiveQuality == appliedJpegQuality ||
      (lastQualityApplyAttemptMillis != 0 &&
       (uint32_t)(currentMillis - lastQualityApplyAttemptMillis) < 2000))
    return;

  lastQualityApplyAttemptMillis = currentMillis;
  sensor_t *cameraSensor = esp_camera_sensor_get();
  if (cameraSensor == NULL)
  {
    bobbyLog("Cannot apply adaptive JPEG quality: camera sensor unavailable.");
    return;
  }

  const int result = cameraSensor->set_quality(cameraSensor, effectiveQuality);
  if (result != 0)
  {
    bobbyLogf("Failed to set adaptive JPEG quality to %d (error %d).",
              effectiveQuality, result);
    return;
  }

  appliedJpegQuality = effectiveQuality;
  lastQualityApplyAttemptMillis = 0;
  bobbyLogf("Camera JPEG quality applied: %d%s.",
            effectiveQuality, weakLinkQualityActive ? " (weak Wi-Fi profile)" : "");
}

void sendRobotPacket(const uint8_t *data, size_t length)
{
  if (robotSerialMutex == NULL)
  {
    robotSerial.write(data, length);
    return;
  }
  xSemaphoreTake(robotSerialMutex, portMAX_DELAY);
  robotSerial.write(data, length);
  xSemaphoreGive(robotSerialMutex);
}

void setManualMotionLease(bool active)
{
  portENTER_CRITICAL(&manualMotionMux);
  manualMotionActive = active;
  lastManualMotionMillis = active ? millis() : 0;
  manualMotionGeneration++;
  portEXIT_CRITICAL(&manualMotionMux);
}

void checkManualMotionTimeout(uint32_t currentMillis)
{
  bool shouldStop = false;
  uint32_t stopGeneration = 0;

  portENTER_CRITICAL(&manualMotionMux);
  if (manualMotionActive && (uint32_t)(currentMillis - lastManualMotionMillis) >= MANUAL_MOTION_TIMEOUT_MS)
  {
    manualMotionActive = false;
    lastManualMotionMillis = 0;
    stopGeneration = ++manualMotionGeneration;
    shouldStop = true;
  }
  portEXIT_CRITICAL(&manualMotionMux);

  if (!shouldStop)
    return;

  if (robotSerialMutex != NULL)
  {
    xSemaphoreTake(robotSerialMutex, portMAX_DELAY);
  }

  portENTER_CRITICAL(&manualMotionMux);
  bool generationStillCurrent = manualMotionGeneration == stopGeneration;
  portEXIT_CRITICAL(&manualMotionMux);

  if (generationStillCurrent)
  {
    const uint8_t stopPacket[4] = {0xAB, 25, 0, 0xFF};
    robotSerial.write(stopPacket, sizeof(stopPacket));
  }

  if (robotSerialMutex != NULL)
  {
    xSemaphoreGive(robotSerialMutex);
  }
}

void serviceWifiRoaming(uint32_t currentMillis)
{
  if (wifiRoamState == WIFI_ROAM_CONNECTING)
  {
    if (WiFi.status() == WL_CONNECTED)
    {
      const uint8_t *connectedBssid = WiFi.BSSID();
      bool connectedToCandidate = connectedBssid != NULL && memcmp(connectedBssid, candidateBssid, sizeof(candidateBssid)) == 0;
      bobbyLog(connectedToCandidate
                   ? "Wi-Fi roaming connected to selected AP."
                   : "Wi-Fi roaming connected to a different AP.");
      wifiRoamState = WIFI_ROAM_IDLE;
      weakSignalSinceMillis = 0;
      previousMillis = currentMillis;
      return;
    }

    if ((uint32_t)(currentMillis - roamConnectStartedMillis) >= WIFI_ROAM_CONNECT_TIMEOUT_MS)
    {
      bobbyLog("Wi-Fi roaming connection timed out; normal reconnect will retry.");
      WiFi.disconnect(false, false);
      wifiRoamState = WIFI_ROAM_IDLE;
      weakSignalSinceMillis = 0;
      previousMillis = currentMillis;
    }
    return;
  }

  if (wifiRoamState == WIFI_ROAM_SCANNING)
  {
    const int scanCount = WiFi.scanComplete();
    if (scanCount == WIFI_SCAN_RUNNING)
      return;

    candidateRssi = -100;
    candidateChannel = 0;
    memset(candidateBssid, 0, sizeof(candidateBssid));

    if (scanCount >= 0)
    {
      const uint8_t *connectedBssid = WiFi.BSSID();
      for (int i = 0; i < scanCount; i++)
      {
        if (WiFi.SSID(i) != st_ssid)
          continue;

        const uint8_t *scanBssid = WiFi.BSSID(i);
        if (scanBssid == NULL || (connectedBssid != NULL && memcmp(scanBssid, connectedBssid, sizeof(candidateBssid)) == 0))
        {
          continue;
        }

        const int scanRssi = WiFi.RSSI(i);
        if (scanRssi > candidateRssi)
        {
          candidateRssi = scanRssi;
          candidateChannel = WiFi.channel(i);
          memcpy(candidateBssid, scanBssid, sizeof(candidateBssid));
        }
      }
      WiFi.scanDelete();
    }
    else
    {
      bobbyLogf("Wi-Fi scan failed with code %d.", scanCount);
    }

    wifiRoamState = WIFI_ROAM_IDLE;
    weakSignalSinceMillis = 0;

    if (candidateChannel > 0 && candidateRssi >= scanStartRssi + WIFI_ROAM_IMPROVEMENT_DB)
    {
      bobbyLogf("Roaming to stronger AP: RSSI %d dBm, channel %d.",
                candidateRssi, candidateChannel);
      WiFi.disconnect(false, false);
      WiFi.begin(st_ssid, st_password, candidateChannel, candidateBssid);
      roamConnectStartedMillis = currentMillis;
      wifiRoamState = WIFI_ROAM_CONNECTING;
      previousMillis = currentMillis;
    }
    else if (scanCount >= 0)
    {
      bobbyLog("No sufficiently stronger AP found.");
    }
    return;
  }

  if (WiFi.status() != WL_CONNECTED)
  {
    wifiConnectedReported = false;
    weakSignalSinceMillis = 0;
    if ((uint32_t)(currentMillis - previousMillis) >= (uint32_t)interval)
    {
      bobbyLog("Reconnecting to Home Wi-Fi...");
      WiFi.setHostname(host);
      WiFi.begin(st_ssid, st_password);
      previousMillis = currentMillis;
    }
    return;
  }

  previousMillis = currentMillis;
  // Log the real radio state once per connection: in WIFI_MODE_APSTA the
  // driver moves the softAP onto the router's channel, so this records the
  // channel actually in use rather than the softAP() argument.
  if (!wifiConnectedReported)
  {
    wifiConnectedReported = true;
    bobbyLogf("Wi-Fi connected: channel %d, RSSI %d dBm.",
              (int)WiFi.channel(), (int)WiFi.RSSI());
    IPAddress sIP = WiFi.localIP();
    bobbyLogf("ST IP address: %s", sIP.toString().c_str());
  }
  if (!wifiRoamingEnabled)
  {
    weakSignalSinceMillis = 0;
    return;
  }

  const int currentRssi = WiFi.RSSI();
  if (currentRssi > WIFI_WEAK_RSSI_DBM)
  {
    weakSignalSinceMillis = 0;
    return;
  }

  if (weakSignalSinceMillis == 0)
  {
    weakSignalSinceMillis = currentMillis;
    return;
  }

  if ((uint32_t)(currentMillis - weakSignalSinceMillis) < WIFI_WEAK_SIGNAL_DURATION_MS || (wifiRoamCooldownStarted && (uint32_t)(currentMillis - lastRoamAttemptMillis) < WIFI_ROAM_COOLDOWN_MS))
  {
    return;
  }

  scanStartRssi = currentRssi;
  lastRoamAttemptMillis = currentMillis;
  wifiRoamCooldownStarted = true;
  const int scanResult = WiFi.scanNetworks(true, false);
  if (scanResult == WIFI_SCAN_FAILED)
  {
    bobbyLog("Could not start Wi-Fi roaming scan.");
    weakSignalSinceMillis = 0;
    return;
  }

  bobbyLogf("Scanning for a stronger AP; current RSSI is %d dBm.", scanStartRssi);
  wifiRoamState = WIFI_ROAM_SCANNING;
}

void sendLcdPacketUnlocked(uint8_t model, uint8_t value)
{
  uint8_t packet[4] = {0xAB, model, value, 0xFF};
  robotSerial.write(packet, sizeof(packet));
}

void sendLcdTextUnlocked(const char *text)
{
  sendLcdPacketUnlocked(APP_LCD_TEXT_BEGIN, 0);
  for (size_t i = 0; text[i] != '\0' && i < 36; i++)
  {
    char character = text[i];
    if (character == '\n')
    {
      sendLcdPacketUnlocked(APP_LCD_TEXT_CHAR, '\n');
    }
    else if (character == '\r')
    {
      continue;
    }
    else if (character >= 32 && character <= 126)
    {
      sendLcdPacketUnlocked(APP_LCD_TEXT_CHAR, (uint8_t)character);
    }
  }
  sendLcdPacketUnlocked(APP_LCD_TEXT_END, 0);
}

bool sendLcdText(const char *text)
{
  if (robotSerialMutex == NULL)
    return false;
  xSemaphoreTake(robotSerialMutex, portMAX_DELAY);
  sendLcdTextUnlocked(text);
  xSemaphoreGive(robotSerialMutex);
  return true;
}

bool setLcdDisplayMode(uint8_t mode)
{
  if ((mode != LCD_MODE_WIFI && mode != LCD_MODE_ROBOT && mode != LCD_MODE_TEXT) ||
      robotSerialMutex == NULL)
    return false;
  lcdDisplayMode = mode;
  xSemaphoreTake(robotSerialMutex, portMAX_DELAY);
  sendLcdPacketUnlocked(APP_LCD_MODE, mode);
  xSemaphoreGive(robotSerialMutex);
  return true;
}

void noteLcdUserText()
{
  // Free text owns the display until something explicitly reclaims it. The
  // previous 60 s timeout meant an AI status line silently reverted to the
  // log feed mid-run, which looked like the LCD had gone stale.
  lcdUserTextHeld = true;
}

bool resumeLcdLogFeed()
{
  lcdUserTextHeld = false;
  lastLcdLogSequence = 0;
  return true;
}

void updateLcdStatus()
{
  if (robotSerialMutex == NULL)
    return;
  uint8_t mode = lcdDisplayMode;
  if (mode != lastLcdStatusMode)
  {
    lastLcdStatusMode = mode;
    lastLcdWifiStatus[0] = '\0';
    lastLcdLogSequence = 0;
  }
  if (mode == LCD_MODE_TEXT)
  {
    // Free text from the web UI owns the display until something explicitly
    // reclaims it, so an AI status line persists instead of being overwritten
    // by unrelated log lines a few seconds later.
    if (lcdUserTextHeld)
      return;
    if (millis() - lastLcdLogPushMillis < LCD_LOG_PUSH_INTERVAL_MS)
      return;
    uint32_t oldest = 0;
    uint32_t latest = 0;
    bobbyGetLogBounds(&oldest, &latest);
    if (latest == 0 || latest == lastLcdLogSequence)
      return;
    BobbyLogEntry entry;
    if (!bobbyGetLogEntry(latest, &entry))
      return;
    // Exactly 32 printable chars, space padded: the Arduino splits the text
    // at char 16 and fully repaints both LCD lines, so padding erases stale
    // characters left by longer previous messages.
    char lcdText[33];
    size_t length = 0;
    for (; length < 32 && entry.message[length] != '\0'; length++)
    {
      char character = entry.message[length];
      lcdText[length] = (character >= 32 && character <= 126) ? character : ' ';
    }
    for (; length < 32; length++)
      lcdText[length] = ' ';
    lcdText[32] = '\0';
    if (sendLcdText(lcdText))
    {
      lastLcdLogSequence = latest;
      lastLcdLogPushMillis = millis();
    }
    return;
  }
  if (mode == LCD_MODE_WIFI)
  {
    // Format straight into the buffer: IPAddress::toString() would allocate a
    // String on every pass, which fragments the heap over long runs.
    char wifiStatus[40];
    if (WiFi.status() == WL_CONNECTED)
    {
      IPAddress staIp = WiFi.localIP();
      snprintf(wifiStatus, sizeof(wifiStatus), "A%s\nS%d.%d.%d.%d",
               WiFi.softAPIP().toString().c_str(),
               staIp[0], staIp[1], staIp[2], staIp[3]);
    }
    else
    {
      snprintf(wifiStatus, sizeof(wifiStatus), "A%s\nSOffline",
               WiFi.softAPIP().toString().c_str());
    }
    if (strcmp(wifiStatus, lastLcdWifiStatus) != 0)
    {
      strncpy(lastLcdWifiStatus, wifiStatus, sizeof(lastLcdWifiStatus) - 1);
      lastLcdWifiStatus[sizeof(lastLcdWifiStatus) - 1] = '\0';
      sendLcdText(wifiStatus);
    }
  }
}

uint8_t updateAudioCrc(uint8_t crc, uint8_t value)
{
  crc ^= value;
  for (uint8_t bit = 0; bit < 8; bit++)
  {
    crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x07) : (uint8_t)(crc << 1);
  }
  return crc;
}

void receiveAudioPackets()
{
  while (robotSerial.available() > 0)
  {
    uint8_t value = (uint8_t)robotSerial.read();

    switch (audioParserState)
    {
    case AUDIO_WAIT_SYNC_1:
      if (value == AUDIO_SYNC_1)
        audioParserState = AUDIO_WAIT_SYNC_2;
      else if (value == BobbyProtocol::kBobbyPacketStart)
        audioParserState = TELEMETRY_READ_COMMAND;
      break;

    case AUDIO_WAIT_SYNC_2:
      if (value == AUDIO_SYNC_2)
      {
        audioParserState = AUDIO_READ_SEQUENCE;
      }
      else
      {
        audioParserState = (value == AUDIO_SYNC_1) ? AUDIO_WAIT_SYNC_2 : AUDIO_WAIT_SYNC_1;
      }
      break;

    case AUDIO_READ_SEQUENCE:
      audioCrc = updateAudioCrc(0, value);
      audioSampleIndex = 0;
      audioParserState = AUDIO_READ_SAMPLES;
      break;

    case AUDIO_READ_SAMPLES:
      audioPacket[audioSampleIndex++] = value;
      audioCrc = updateAudioCrc(audioCrc, value);
      if (audioSampleIndex == AUDIO_PACKET_SAMPLES)
      {
        audioParserState = AUDIO_READ_CRC;
      }
      break;

    case AUDIO_READ_CRC:
      if (value == audioCrc)
      {
        // Only buffer audio when a client is actually listening. The Arduino
        // sends continuously, so without this gate the ring is filled and
        // immediately discarded, and the serial link stays half-occupied by
        // data nobody reads. Skipping the copy frees that bandwidth for
        // telemetry and motor commands.
        if (audioClientConnected)
        {
          portENTER_CRITICAL(&audioRingMux);
          for (size_t i = 0; i < AUDIO_PACKET_SAMPLES; i++)
          {
            size_t nextHead = (audioHead + 1) % AUDIO_RING_SIZE;
            if (nextHead == audioTail)
            {
              audioTail = (audioTail + 1) % AUDIO_RING_SIZE;
            }
            audioRing[audioHead] = audioPacket[i];
            audioHead = nextHead;
          }
          portEXIT_CRITICAL(&audioRingMux);
        }
      }
      audioParserState = AUDIO_WAIT_SYNC_1;
      break;

    case TELEMETRY_READ_COMMAND:
      telemetryCommand = value;
      audioParserState = TELEMETRY_READ_VALUE;
      break;

    case TELEMETRY_READ_VALUE:
      telemetryValue = value;
      audioParserState = TELEMETRY_READ_END;
      break;

    case TELEMETRY_READ_END:
      if (value == BobbyProtocol::kBobbyPacketEnd)
      {
        portENTER_CRITICAL(&telemetryMux);
        if (telemetryCommand == APP_ULTRASONIC)
        {
          ultrasonicDistanceCm = telemetryValue;
          ultrasonicUpdatedMillis = millis();
        }
        else if (telemetryCommand == APP_TOF)
        {
          tofDistanceCm = telemetryValue;
          tofUpdatedMillis = millis();
        }
        else if (telemetryCommand == APP_TOF_STATUS)
        {
          tofStatus = telemetryValue;
        }
        else if (telemetryCommand == APP_I2C_SCAN)
        {
          i2cScan = telemetryValue;
        }
        portEXIT_CRITICAL(&telemetryMux);
      }
      audioParserState = AUDIO_WAIT_SYNC_1;
      break;
    }
  }
}

size_t readMicAudioSamples(uint8_t *destination, size_t maxSamples)
{
  size_t samplesRead = 0;
  portENTER_CRITICAL(&audioRingMux);
  while (samplesRead < maxSamples && audioTail != audioHead)
  {
    destination[samplesRead++] = audioRing[audioTail];
    audioTail = (audioTail + 1) % AUDIO_RING_SIZE;
  }
  portEXIT_CRITICAL(&audioRingMux);
  return samplesRead;
}

// Read one CRLF-terminated line into a fixed buffer without heap allocation.
// Returns false on timeout/disconnect. Overlong lines are truncated but still
// consumed up to the newline so the parser stays in sync.
static bool readLineNoAlloc(WiFiClient &client, char *buffer, size_t capacity)
{
  size_t length = 0;
  bool sawAny = false;
  while (client.connected() || client.available())
  {
    const int next = client.read();
    if (next < 0)
    {
      break;
    }
    sawAny = true;
    if (next == '\n')
    {
      break;
    }
    if (next == '\r')
    {
      continue;
    }
    if (length + 1 < capacity)
    {
      buffer[length++] = (char)next;
    }
  }
  buffer[length] = '\0';
  return sawAny;
}

void audioServerTask(void *parameter)
{
  (void)parameter;
  // Larger read chunks reduce syscall overhead and let TCP coalesce fewer,
  // bigger segments instead of a bursty trickle.
  uint8_t samples[512];
  char requestLine[64];

  for (;;)
  {
    WiFiClient client = audioServer.available();
    if (!client)
    {
      vTaskDelay(pdMS_TO_TICKS(10));
      continue;
    }

    client.setTimeout(1000);
    if (!readLineNoAlloc(client, requestLine, sizeof(requestLine)))
    {
      client.stop();
      continue;
    }
    // Drain the remaining request headers.
    char headerLine[64];
    while (readLineNoAlloc(client, headerLine, sizeof(headerLine)))
    {
      if (headerLine[0] == '\0')
        break;
    }

    if (strncmp(requestLine, "GET /audio ", 11) == 0)
    {
      // Respond as HTTP/1.0 on purpose. This is an unbounded stream with no
      // Content-Length and no chunked framing, so the body ends only when the
      // connection closes. An HTTP/1.1 client would wait forever for framing
      // information and read zero bytes; HTTP/1.0 clients correctly read until
      // close. A server may always answer with a lower protocol version.
      client.print("HTTP/1.0 200 OK\r\n"
                   "Content-Type: application/octet-stream\r\n"
                   "Access-Control-Allow-Origin: *\r\n"
                   "Cache-Control: no-store\r\n"
                   "Connection: close\r\n\r\n");

      // Tell the serial parser to start buffering microphone frames. Until
      // this point they were being discarded, which is what keeps the serial
      // link free for telemetry when nobody is listening.
      audioClientConnected = true;

      // Bound how long a single write may block.
      //
      // NetworkClient::write() retries up to WIFI_CLIENT_MAX_WRITE_RETRY (10)
      // times, each gated by a 1 s select(). A client that vanishes without a
      // clean close therefore blocks this task for up to ~10 s per write, and
      // this task owns the only audio socket. A 1 s timeout keeps the retry
      // window short without affecting a healthy client, which returns as soon
      // as the bytes are accepted.
      client.setTimeout(1000);

      while (client.connected())
      {
        size_t count = readMicAudioSamples(samples, sizeof(samples));
        if (count == 0)
        {
          // The ring is momentarily empty. Yield briefly rather than spinning,
          // but keep the delay short so playback does not starve.
          vTaskDelay(pdMS_TO_TICKS(1));
          continue;
        }
        if (client.write(samples, count) != count)
          break;
      }

      // Clear the flag on every exit path, including the write-failure break
      // above, so a dropped client does not leave audio buffering enabled.
      audioClientConnected = false;
    }
    else
    {
      client.print("HTTP/1.0 404 Not Found\r\n"
                   "Content-Length: 0\r\n"
                   "Connection: close\r\n\r\n");
    }

    client.stop();
  }
}
