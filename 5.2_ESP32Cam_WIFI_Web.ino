#include "esp_camera.h"
#include <WiFi.h>
#include <string.h>
#include "soc/soc.h"
#include "soc/rtc_cntl_reg.h"
#include "freertos/semphr.h"

#define CAMERA_MODEL_AI_THINKER

#define LED 4
extern int gpLed = 4;

// Wifi
const char *st_ssid = WIFI_STA_SSID;
const char *st_password = WIFI_STA_PASSWORD;
const char *host = "SELENE-BOBBY";

unsigned long previousMillis = 0;
const long interval = 30000;  // Check home Wi-Fi every 30 seconds
const int WIFI_WEAK_RSSI_DBM = -70;
const int WIFI_ROAM_IMPROVEMENT_DB = 5;
const uint32_t WIFI_WEAK_SIGNAL_DURATION_MS = 8000;
const uint32_t WIFI_ROAM_COOLDOWN_MS = 60000;
const uint32_t WIFI_ROAM_CONNECT_TIMEOUT_MS = 15000;

enum WifiRoamState : uint8_t {
  WIFI_ROAM_IDLE,
  WIFI_ROAM_SCANNING,
  WIFI_ROAM_CONNECTING
};

WifiRoamState wifiRoamState = WIFI_ROAM_IDLE;
uint32_t weakSignalSinceMillis = 0;
uint32_t lastRoamAttemptMillis = 0;
uint32_t roamConnectStartedMillis = 0;
bool wifiRoamCooldownStarted = false;
int scanStartRssi = -100;
int candidateRssi = -100;
int candidateChannel = 0;
uint8_t candidateBssid[6] = {};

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
uint32_t audioPacketsReceived = 0;
uint32_t audioPacketsRejected = 0;

enum AudioParserState : uint8_t {
  AUDIO_WAIT_SYNC_1,
  AUDIO_WAIT_SYNC_2,
  AUDIO_READ_SEQUENCE,
  AUDIO_READ_SAMPLES,
  AUDIO_READ_CRC
};

AudioParserState audioParserState = AUDIO_WAIT_SYNC_1;
size_t audioSampleIndex = 0;
uint8_t audioCrc = 0;

unsigned long lastAudioReportMillis = 0;
uint32_t reportedAudioPackets = 0;
uint32_t reportedAudioRejects = 0;

// LCD
const uint8_t LCD_MODE_WIFI = 1;
const uint8_t LCD_MODE_ROBOT = 2;
const uint8_t LCD_MODE_AUDIO = 3;
const uint8_t LCD_MODE_TEXT = 4;

const uint8_t APP_LCD_MODE = 31;
const uint8_t APP_LCD_TEXT_BEGIN = 32;
const uint8_t APP_LCD_TEXT_CHAR = 33;
const uint8_t APP_LCD_TEXT_END = 34;

volatile uint8_t lcdDisplayMode = LCD_MODE_ROBOT;
SemaphoreHandle_t robotSerialMutex = NULL;
uint8_t lastLcdStatusMode = 0;
char lastLcdWifiStatus[40] = "";
uint32_t lastLcdAudioPackets = UINT32_MAX;
uint32_t lastLcdAudioRejects = UINT32_MAX;
unsigned long lastLcdAudioUpdateMillis = 0;

volatile bool robotStandby = false;
portMUX_TYPE manualMotionMux = portMUX_INITIALIZER_UNLOCKED;
bool manualMotionActive = false;
uint32_t lastManualMotionMillis = 0;
uint32_t manualMotionGeneration = 0;
const uint32_t MANUAL_MOTION_TIMEOUT_MS = 1200;

void CameraWebServer_init();

WiFiServer server(100);
WiFiServer audioServer(82);

size_t readMicAudioSamples(uint8_t *destination, size_t maxSamples);
void audioServerTask(void *parameter);
void updateLcdStatus(unsigned long currentMillis);
void sendRobotPacket(const uint8_t *data, size_t length);
bool setLcdDisplayMode(uint8_t mode);
bool sendLcdText(const char *text);
bool setRobotStandby(bool enabled);
bool isRobotInStandby();
void setManualMotionLease(bool active);
void checkManualMotionTimeout(uint32_t currentMillis);
void serviceWifiRoaming(uint32_t currentMillis);

void setup() {
  WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0);  // prevent brownouts by silencing them

  Serial.begin(250000);
  robotSerialMutex = xSemaphoreCreateMutex();
  if (robotSerialMutex == NULL) {
    Serial.println("Serial transmit mutex creation failed");
  }
  Serial.setDebugOutput(true);
  Serial.println();

  CameraWebServer_init();
  setRobotStandby(false);

  pinMode(gpLed, OUTPUT);  //Light

  //This is now depreciated
  // ledcSetup(7, 5000, 8);
  // ledcAttachPin(gpLed, 7);  //pin4 is LED

  //New implementation
  ledcAttach(gpLed, 5000, 8);

  server.begin();
  audioServer.begin();
  BaseType_t audioTaskResult = xTaskCreatePinnedToCore(audioServerTask, "audioServer", 4096, NULL, 1, NULL, 0);
  if (audioTaskResult != pdPASS) {
    Serial.println("Audio server task creation failed");
  }

  for (int i = 0; i < 5; i++) {
    ledcWrite(gpLed, 10);  // flash led
    delay(50);
    ledcWrite(gpLed, 0);
    delay(50);
  }
}

void loop() {
  unsigned long currentMillis = millis();
  checkManualMotionTimeout(currentMillis);
  serviceWifiRoaming(currentMillis);
  receiveAudioPackets();
  reportAudioPacketStatus(currentMillis);
  updateLcdStatus(currentMillis);
}

void sendRobotPacket(const uint8_t *data, size_t length) {
  if (robotSerialMutex == NULL) {
    if (!robotStandby) Serial.write(data, length);
    return;
  }
  xSemaphoreTake(robotSerialMutex, portMAX_DELAY);
  if (!robotStandby) Serial.write(data, length);
  xSemaphoreGive(robotSerialMutex);
}

void setManualMotionLease(bool active) {
  portENTER_CRITICAL(&manualMotionMux);
  manualMotionActive = active;
  lastManualMotionMillis = active ? millis() : 0;
  manualMotionGeneration++;
  portEXIT_CRITICAL(&manualMotionMux);
}

void checkManualMotionTimeout(uint32_t currentMillis) {
  bool shouldStop = false;
  uint32_t stopGeneration = 0;

  portENTER_CRITICAL(&manualMotionMux);
  if (manualMotionActive &&
      (uint32_t)(currentMillis - lastManualMotionMillis) >= MANUAL_MOTION_TIMEOUT_MS) {
    manualMotionActive = false;
    lastManualMotionMillis = 0;
    stopGeneration = ++manualMotionGeneration;
    shouldStop = true;
  }
  portEXIT_CRITICAL(&manualMotionMux);

  if (!shouldStop) return;

  if (robotSerialMutex != NULL) {
    xSemaphoreTake(robotSerialMutex, portMAX_DELAY);
  }

  portENTER_CRITICAL(&manualMotionMux);
  bool generationStillCurrent = manualMotionGeneration == stopGeneration;
  portEXIT_CRITICAL(&manualMotionMux);

  if (generationStillCurrent && !robotStandby) {
    const uint8_t stopPacket[4] = { 0xAB, 25, 0, 0xFF };
    Serial.write(stopPacket, sizeof(stopPacket));
  }

  if (robotSerialMutex != NULL) {
    xSemaphoreGive(robotSerialMutex);
  }
}

bool setRobotStandby(bool enabled) {
  if (robotSerialMutex == NULL) return false;
  setManualMotionLease(false);
  xSemaphoreTake(robotSerialMutex, portMAX_DELAY);
  uint8_t packet[4] = { 0xAB, 35, enabled ? 1 : 0, 0xFF };
  Serial.write(packet, sizeof(packet));
  robotStandby = enabled;
  xSemaphoreGive(robotSerialMutex);
  portENTER_CRITICAL(&audioRingMux);
  audioHead = 0;
  audioTail = 0;
  portEXIT_CRITICAL(&audioRingMux);
  return true;
}

bool isRobotInStandby() {
  return robotStandby;
}

void serviceWifiRoaming(uint32_t currentMillis) {
  if (wifiRoamState == WIFI_ROAM_CONNECTING) {
    if (WiFi.status() == WL_CONNECTED) {
      const uint8_t *connectedBssid = WiFi.BSSID();
      bool connectedToCandidate = connectedBssid != NULL &&
                                  memcmp(connectedBssid, candidateBssid, sizeof(candidateBssid)) == 0;
      Serial.println(connectedToCandidate
                       ? "Wi-Fi roaming connected to selected AP."
                       : "Wi-Fi roaming connected to a different AP.");
      wifiRoamState = WIFI_ROAM_IDLE;
      weakSignalSinceMillis = 0;
      previousMillis = currentMillis;
      return;
    }

    if ((uint32_t)(currentMillis - roamConnectStartedMillis) >= WIFI_ROAM_CONNECT_TIMEOUT_MS) {
      Serial.println("Wi-Fi roaming connection timed out; normal reconnect will retry.");
      WiFi.disconnect(false, false);
      wifiRoamState = WIFI_ROAM_IDLE;
      weakSignalSinceMillis = 0;
      previousMillis = currentMillis;
    }
    return;
  }

  if (wifiRoamState == WIFI_ROAM_SCANNING) {
    const int scanCount = WiFi.scanComplete();
    if (scanCount == WIFI_SCAN_RUNNING) return;

    candidateRssi = -100;
    candidateChannel = 0;
    memset(candidateBssid, 0, sizeof(candidateBssid));

    if (scanCount >= 0) {
      const uint8_t *connectedBssid = WiFi.BSSID();
      for (int i = 0; i < scanCount; i++) {
        if (WiFi.SSID(i) != st_ssid) continue;

        const uint8_t *scanBssid = WiFi.BSSID(i);
        if (scanBssid == NULL ||
            (connectedBssid != NULL && memcmp(scanBssid, connectedBssid, sizeof(candidateBssid)) == 0)) {
          continue;
        }

        const int scanRssi = WiFi.RSSI(i);
        if (scanRssi > candidateRssi) {
          candidateRssi = scanRssi;
          candidateChannel = WiFi.channel(i);
          memcpy(candidateBssid, scanBssid, sizeof(candidateBssid));
        }
      }
      WiFi.scanDelete();
    } else {
      Serial.printf("Wi-Fi scan failed with code %d.\n", scanCount);
    }

    wifiRoamState = WIFI_ROAM_IDLE;
    weakSignalSinceMillis = 0;

    if (candidateChannel > 0 &&
        candidateRssi >= scanStartRssi + WIFI_ROAM_IMPROVEMENT_DB) {
      Serial.printf("Roaming to stronger AP: RSSI %d dBm, channel %d.\n",
                    candidateRssi, candidateChannel);
      WiFi.disconnect(false, false);
      WiFi.begin(st_ssid, st_password, candidateChannel, candidateBssid);
      roamConnectStartedMillis = currentMillis;
      wifiRoamState = WIFI_ROAM_CONNECTING;
      previousMillis = currentMillis;
    } else if (scanCount >= 0) {
      Serial.println("No sufficiently stronger AP found.");
    }
    return;
  }

  if (WiFi.status() != WL_CONNECTED) {
    weakSignalSinceMillis = 0;
    if ((uint32_t)(currentMillis - previousMillis) >= (uint32_t)interval) {
      Serial.println("Reconnecting to Home Wi-Fi...");
      WiFi.setHostname(host);
      WiFi.begin(st_ssid, st_password);
      previousMillis = currentMillis;
    }
    return;
  }

  previousMillis = currentMillis;
  const int currentRssi = WiFi.RSSI();
  if (currentRssi > WIFI_WEAK_RSSI_DBM) {
    weakSignalSinceMillis = 0;
    return;
  }

  if (weakSignalSinceMillis == 0) {
    weakSignalSinceMillis = currentMillis;
    return;
  }

  if ((uint32_t)(currentMillis - weakSignalSinceMillis) < WIFI_WEAK_SIGNAL_DURATION_MS ||
      (wifiRoamCooldownStarted &&
       (uint32_t)(currentMillis - lastRoamAttemptMillis) < WIFI_ROAM_COOLDOWN_MS)) {
    return;
  }

  scanStartRssi = currentRssi;
  lastRoamAttemptMillis = currentMillis;
  wifiRoamCooldownStarted = true;
  const int scanResult = WiFi.scanNetworks(true, false);
  if (scanResult == WIFI_SCAN_FAILED) {
    Serial.println("Could not start Wi-Fi roaming scan.");
    weakSignalSinceMillis = 0;
    return;
  }

  Serial.printf("Scanning for a stronger AP; current RSSI is %d dBm.\n", scanStartRssi);
  wifiRoamState = WIFI_ROAM_SCANNING;
}

void sendLcdPacketUnlocked(uint8_t model, uint8_t value) {
  uint8_t packet[4] = { 0xAB, model, value, 0xFF };
  Serial.write(packet, sizeof(packet));
}

void sendLcdTextUnlocked(const char *text) {
  sendLcdPacketUnlocked(APP_LCD_TEXT_BEGIN, 0);
  for (size_t i = 0; text[i] != '\0' && i < 36; i++) {
    char character = text[i];
    if (character == '\n') {
      sendLcdPacketUnlocked(APP_LCD_TEXT_CHAR, '\n');
    } else if (character == '\r') {
      continue;
    } else if (character >= 32 && character <= 126) {
      sendLcdPacketUnlocked(APP_LCD_TEXT_CHAR, (uint8_t)character);
    }
  }
  sendLcdPacketUnlocked(APP_LCD_TEXT_END, 0);
}

bool sendLcdText(const char *text) {
  if (robotSerialMutex == NULL) return false;
  xSemaphoreTake(robotSerialMutex, portMAX_DELAY);
  sendLcdTextUnlocked(text);
  xSemaphoreGive(robotSerialMutex);
  return true;
}

bool setLcdDisplayMode(uint8_t mode) {
  if (mode < LCD_MODE_WIFI || mode > LCD_MODE_TEXT || robotSerialMutex == NULL) return false;
  lcdDisplayMode = mode;
  xSemaphoreTake(robotSerialMutex, portMAX_DELAY);
  sendLcdPacketUnlocked(APP_LCD_MODE, mode);
  xSemaphoreGive(robotSerialMutex);
  return true;
}

void updateLcdStatus(unsigned long currentMillis) {
  if (robotSerialMutex == NULL) return;
  uint8_t mode = lcdDisplayMode;
  if (mode != lastLcdStatusMode) {
    lastLcdStatusMode = mode;
    lastLcdWifiStatus[0] = '\0';
    lastLcdAudioPackets = UINT32_MAX;
    lastLcdAudioRejects = UINT32_MAX;
    lastLcdAudioUpdateMillis = currentMillis - 1000;
  }
  if (mode == LCD_MODE_TEXT) return;
  if (mode == LCD_MODE_WIFI) {
    String apIp = WiFi.softAPIP().toString();
    String staIp = WiFi.status() == WL_CONNECTED ? WiFi.localIP().toString() : "Offline";
    char wifiStatus[40];
    snprintf(wifiStatus, sizeof(wifiStatus), "A%s\nS%s", apIp.c_str(), staIp.c_str());
    if (strcmp(wifiStatus, lastLcdWifiStatus) != 0) {
      strncpy(lastLcdWifiStatus, wifiStatus, sizeof(lastLcdWifiStatus) - 1);
      lastLcdWifiStatus[sizeof(lastLcdWifiStatus) - 1] = '\0';
      sendLcdText(wifiStatus);
    }
  } else if (mode == LCD_MODE_AUDIO && currentMillis - lastLcdAudioUpdateMillis >= 1000) {
    lastLcdAudioUpdateMillis = currentMillis;
    uint32_t received;
    uint32_t rejected;
    portENTER_CRITICAL(&audioRingMux);
    received = audioPacketsReceived;
    rejected = audioPacketsRejected;
    portEXIT_CRITICAL(&audioRingMux);
    if (received != lastLcdAudioPackets || rejected != lastLcdAudioRejects) {
      lastLcdAudioPackets = received;
      lastLcdAudioRejects = rejected;
      char statusText[33];
      snprintf(statusText, sizeof(statusText), "Rx:%lu\nCRC:%lu",
               (unsigned long)received, (unsigned long)rejected);
      sendLcdText(statusText);
    }
  }
}

uint8_t updateAudioCrc(uint8_t crc, uint8_t value) {
  crc ^= value;
  for (uint8_t bit = 0; bit < 8; bit++) {
    crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x07) : (uint8_t)(crc << 1);
  }
  return crc;
}

void receiveAudioPackets() {
  while (Serial.available() > 0) {
    uint8_t value = (uint8_t)Serial.read();

    switch (audioParserState) {
      case AUDIO_WAIT_SYNC_1:
        if (value == AUDIO_SYNC_1) audioParserState = AUDIO_WAIT_SYNC_2;
        break;

      case AUDIO_WAIT_SYNC_2:
        if (value == AUDIO_SYNC_2) {
          audioParserState = AUDIO_READ_SEQUENCE;
        } else {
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
        if (audioSampleIndex == AUDIO_PACKET_SAMPLES) {
          audioParserState = AUDIO_READ_CRC;
        }
        break;

      case AUDIO_READ_CRC:
        if (value == audioCrc) {
          portENTER_CRITICAL(&audioRingMux);
          for (size_t i = 0; i < AUDIO_PACKET_SAMPLES; i++) {
            size_t nextHead = (audioHead + 1) % AUDIO_RING_SIZE;
            if (nextHead == audioTail) {
              audioTail = (audioTail + 1) % AUDIO_RING_SIZE;
            }
            audioRing[audioHead] = audioPacket[i];
            audioHead = nextHead;
          }
          audioPacketsReceived++;
          portEXIT_CRITICAL(&audioRingMux);
        } else {
          portENTER_CRITICAL(&audioRingMux);
          audioPacketsRejected++;
          portEXIT_CRITICAL(&audioRingMux);
        }
        audioParserState = AUDIO_WAIT_SYNC_1;
        break;
    }
  }
}

size_t readMicAudioSamples(uint8_t *destination, size_t maxSamples) {
  size_t samplesRead = 0;
  portENTER_CRITICAL(&audioRingMux);
  while (samplesRead < maxSamples && audioTail != audioHead) {
    destination[samplesRead++] = audioRing[audioTail];
    audioTail = (audioTail + 1) % AUDIO_RING_SIZE;
  }
  portEXIT_CRITICAL(&audioRingMux);
  return samplesRead;
}

void audioServerTask(void *parameter) {
  (void)parameter;
  uint8_t samples[128];

  for (;;) {
    WiFiClient client = audioServer.available();
    if (!client) {
      vTaskDelay(pdMS_TO_TICKS(10));
      continue;
    }

    client.setTimeout(1000);
    String requestLine = client.readStringUntil('\n');
    while (client.connected()) {
      String headerLine = client.readStringUntil('\n');
      if (headerLine == "\r" || headerLine.length() == 0) break;
    }

    if (requestLine.startsWith("GET /audio ")) {
      client.print("HTTP/1.1 200 OK\r\n"
                   "Content-Type: application/octet-stream\r\n"
                   "Access-Control-Allow-Origin: *\r\n"
                   "Cache-Control: no-store\r\n"
                   "Connection: close\r\n\r\n");

      while (client.connected()) {
        size_t count = readMicAudioSamples(samples, sizeof(samples));
        if (count == 0) {
          vTaskDelay(pdMS_TO_TICKS(2));
          continue;
        }
        if (client.write(samples, count) != count) break;
      }
    } else {
      client.print("HTTP/1.1 404 Not Found\r\n"
                   "Content-Length: 0\r\n"
                   "Connection: close\r\n\r\n");
    }

    client.stop();
  }
}

void reportAudioPacketStatus(unsigned long currentMillis) {
  if (currentMillis - lastAudioReportMillis < 1000) return;
  lastAudioReportMillis = currentMillis;

  uint32_t received;
  uint32_t rejected;
  portENTER_CRITICAL(&audioRingMux);
  received = audioPacketsReceived;
  rejected = audioPacketsRejected;
  portEXIT_CRITICAL(&audioRingMux);

  if (received != reportedAudioPackets || rejected != reportedAudioRejects) {
    Serial.printf("Audio packets: %lu received, %lu rejected (CRC)\n",
                  (unsigned long)received, (unsigned long)rejected);
    reportedAudioPackets = received;
    reportedAudioRejects = rejected;
  }
}
