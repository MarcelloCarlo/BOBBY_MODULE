#include "esp_camera.h"
#include <WiFi.h>
#include <string.h>
#include "esp_system.h"
#include "freertos/semphr.h"
#include "diagnostic_log.h"

#define CAMERA_MODEL_AI_THINKER

extern int gpLed = 4;
// extern is required so app_httpd.cpp can link to this (const defaults to
// internal linkage in C++). true = Arduino drives the flash LED, false = the
// ESP32-CAM onboard LED is used.
extern const bool useArduinoLED = true;

// Wifi
const char *st_ssid = WIFI_STA_SSID;
const char *st_password = WIFI_STA_PASSWORD;
const char *host = "SELENE-BOBBY";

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
const size_t AUDIO_RING_SIZE = 8192;

uint8_t audioPacket[AUDIO_PACKET_SAMPLES];
uint8_t audioRing[AUDIO_RING_SIZE];
size_t audioHead = 0;
size_t audioTail = 0;
portMUX_TYPE audioRingMux = portMUX_INITIALIZER_UNLOCKED;

enum AudioParserState : uint8_t
{
  AUDIO_WAIT_SYNC_1,
  AUDIO_WAIT_SYNC_2,
  AUDIO_READ_SEQUENCE,
  AUDIO_READ_SAMPLES,
  AUDIO_READ_CRC
};

AudioParserState audioParserState = AUDIO_WAIT_SYNC_1;
size_t audioSampleIndex = 0;
uint8_t audioCrc = 0;

// LCD
const uint8_t LCD_MODE_WIFI = 1;
const uint8_t LCD_MODE_ROBOT = 2;
const uint8_t LCD_MODE_TEXT = 4;

const uint8_t APP_LCD_MODE = 31;
const uint8_t APP_LCD_TEXT_BEGIN = 32;
const uint8_t APP_LCD_TEXT_CHAR = 33;
const uint8_t APP_LCD_TEXT_END = 34;

volatile uint8_t lcdDisplayMode = LCD_MODE_TEXT;
SemaphoreHandle_t robotSerialMutex = NULL;
uint8_t lastLcdStatusMode = 0;
char lastLcdWifiStatus[40] = "";
uint32_t lastLcdLogSequence = 0;
uint32_t lastLcdLogPushMillis = 0;
uint32_t lcdTextHoldUntilMillis = 0;
const uint32_t LCD_LOG_PUSH_INTERVAL_MS = 2000;
const uint32_t LCD_USER_TEXT_HOLD_MS = 60000;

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

void setup()
{
  Serial.begin(250000);
  // Serial carries robot packets too; keep text diagnostics on Wi-Fi.
  Serial.setDebugOutput(false);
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
  pinMode(gpLed, OUTPUT); // Light

  // This is now depreciated
  //  ledcSetup(7, 5000, 8);
  //  ledcAttachPin(gpLed, 7);  //pin4 is LED

  // New implementation
  ledcAttach(gpLed, 5000, 8);

  audioServer.begin();
  BaseType_t audioTaskResult = xTaskCreate(audioServerTask, "audioServer", 4096, NULL, 1, NULL);
  if (audioTaskResult != pdPASS)
  {
    bobbyLog("Audio server task creation failed");
  }

  // ESP32's Hello notifier LED
  for (int i = 0; i < 5; i++)
  {
    ledcWrite(gpLed, 10); // flash led
    delay(50);
    ledcWrite(gpLed, 0);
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
    Serial.write(data, length);
    return;
  }
  xSemaphoreTake(robotSerialMutex, portMAX_DELAY);
  Serial.write(data, length);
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
    Serial.write(stopPacket, sizeof(stopPacket));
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
  Serial.write(packet, sizeof(packet));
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
  lcdTextHoldUntilMillis = millis() + LCD_USER_TEXT_HOLD_MS;
}

bool resumeLcdLogFeed()
{
  lcdTextHoldUntilMillis = 0;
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
    // Free text from the web UI wins for a while before logs resume.
    if (lcdTextHoldUntilMillis != 0 && millis() < lcdTextHoldUntilMillis)
      return;
    lcdTextHoldUntilMillis = 0;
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
    String apIp = WiFi.softAPIP().toString();
    String staIp = WiFi.status() == WL_CONNECTED ? WiFi.localIP().toString() : "Offline";
    char wifiStatus[40];
    snprintf(wifiStatus, sizeof(wifiStatus), "A%s\nS%s", apIp.c_str(), staIp.c_str());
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
  while (Serial.available() > 0)
  {
    uint8_t value = (uint8_t)Serial.read();

    switch (audioParserState)
    {
    case AUDIO_WAIT_SYNC_1:
      if (value == AUDIO_SYNC_1)
        audioParserState = AUDIO_WAIT_SYNC_2;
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

void audioServerTask(void *parameter)
{
  (void)parameter;
  uint8_t samples[128];

  for (;;)
  {
    WiFiClient client = audioServer.available();
    if (!client)
    {
      vTaskDelay(pdMS_TO_TICKS(10));
      continue;
    }

    client.setTimeout(1000);
    String requestLine = client.readStringUntil('\n');
    while (client.connected())
    {
      String headerLine = client.readStringUntil('\n');
      if (headerLine == "\r" || headerLine.length() == 0)
        break;
    }

    if (requestLine.startsWith("GET /audio "))
    {
      client.print("HTTP/1.1 200 OK\r\n"
                   "Content-Type: application/octet-stream\r\n"
                   "Access-Control-Allow-Origin: *\r\n"
                   "Cache-Control: no-store\r\n"
                   "Connection: close\r\n\r\n");

      while (client.connected())
      {
        size_t count = readMicAudioSamples(samples, sizeof(samples));
        if (count == 0)
        {
          vTaskDelay(pdMS_TO_TICKS(2));
          continue;
        }
        if (client.write(samples, count) != count)
          break;
      }
    }
    else
    {
      client.print("HTTP/1.1 404 Not Found\r\n"
                   "Content-Length: 0\r\n"
                   "Connection: close\r\n\r\n");
    }

    client.stop();
  }
}
