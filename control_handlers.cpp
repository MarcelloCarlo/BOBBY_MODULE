// /control command dispatch and /status telemetry.
//
// Split out of app_httpd.cpp so the web server setup, camera streaming, and
// asset serving stay readable. Shared declarations live in
// app_httpd_internal.h.

#include <esp32-hal-ledc.h>
#include "esp_http_server.h"
#include "esp_camera.h"
#include "Arduino.h"
#include <WiFi.h>
#include "diagnostic_log.h"
#include <stdlib.h>
#include <string.h>
#include <BobbyProtocol.h>
#include "app_httpd_internal.h"

extern int gpLed;
extern const bool useArduinoLED;
extern void sendRobotPacket(const uint8_t *data, size_t length);
extern bool setLcdDisplayMode(uint8_t mode);
extern bool sendLcdText(const char *text);
extern void setManualMotionLease(bool active);
extern uint32_t getFirmwareBootCount();
extern uint32_t getFirmwareResetReason();
extern void noteLcdUserText();
extern bool resumeLcdLogFeed();
extern void setRequestedJpegQuality(uint8_t quality);
extern void setAdaptiveJpegQualityEnabled(bool enabled);
extern bool getAdaptiveJpegQualityEnabled();
extern bool getWeakLinkQualityActive();
extern uint8_t getUltrasonicDistanceCm();
extern uint32_t getUltrasonicAgeMillis();
extern uint8_t getTofDistanceCm();
extern uint32_t getTofAgeMillis();
extern uint8_t getTofStatus();
extern uint8_t getI2cScan();
extern uint8_t getReportedSpeed();
extern void persistSpeed(uint8_t val);
extern void persistServo(uint8_t val);

// Motor direction values and App protocol commands come from the shared
// BobbyProtocol library so the ESP32 and Arduino sides cannot drift apart.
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
constexpr uint8_t kCmdFlash = BobbyProtocol::kBobbyCmdFlash;

static int lcdHexDigit(char character) {
  if (character >= '0' && character <= '9')
    return character - '0';
  if (character >= 'A' && character <= 'F')
    return character - 'A' + 10;
  if (character >= 'a' && character <= 'f')
    return character - 'a' + 10;
  return -1;
}

static void decodeLcdQueryValue(char *value) {
  char *read = value;
  char *write = value;
  while (*read) {
    if (*read == '+') {
      *write++ = ' ';
      read++;
    } else if (read[0] == '%' && lcdHexDigit(read[1]) >= 0 && lcdHexDigit(read[2]) >= 0) {
      *write++ = (char)((lcdHexDigit(read[1]) << 4) | lcdHexDigit(read[2]));
      read += 3;
    } else {
      *write++ = *read++;
    }
  }
  *write = '\0';
}

// ---------------------------------------------------------------------------
// /control command dispatch
//
// Each handler receives the parsed query and returns 0 on success or non-zero
// to produce an HTTP 500. Keeping them in a table replaces the previous
// ~230-line if/else chain and makes adding a command a one-line change.
// ---------------------------------------------------------------------------
struct CmdContext {
  char *variable;
  char *value;
  int val;
  sensor_t *sensor;
  byte *txdata;
};

typedef int (*CmdHandlerFn)(CmdContext &ctx);

static int handleLcdCmd(CmdContext &ctx) {
  if (!strcmp(ctx.value, "wifi"))
    return setLcdDisplayMode(BobbyProtocol::kBobbyLcdModeWifi) ? 0 : -1;
  if (!strcmp(ctx.value, "mode"))
    return setLcdDisplayMode(BobbyProtocol::kBobbyLcdModeRobot) ? 0 : -1;
  if (!strcmp(ctx.value, "text")) {
    // Selecting "Free text" must also claim the display. Without this the log
    // feed kept running and overwrote the user's text within one push
    // interval, so the mode looked broken until a text was actually sent.
    if (!setLcdDisplayMode(BobbyProtocol::kBobbyLcdModeText))
      return -1;
    noteLcdUserText();
    return 0;
  }
  if (!strcmp(ctx.value, "logs"))
    return (setLcdDisplayMode(BobbyProtocol::kBobbyLcdModeText) && resumeLcdLogFeed()) ? 0 : -1;
  return -1;
}

static int handleLcdTextCmd(CmdContext &ctx) {
  decodeLcdQueryValue(ctx.value);
  if (strlen(ctx.value) > 32)
    return -1;
  char lcdText[33];
  size_t textLength = strlen(ctx.value);
  for (size_t i = 0; i < textLength; i++) {
    char character = ctx.value[i];
    lcdText[i] = (character >= 32 && character <= 126) ? character : ' ';
  }
  lcdText[textLength] = '\0';
  if (!setLcdDisplayMode(BobbyProtocol::kBobbyLcdModeText) || !sendLcdText(lcdText))
    return -1;
  noteLcdUserText();
  return 0;
}

static int handleFramesizeCmd(CmdContext &ctx) {
  int val = ctx.val;
  if (val < 0)
    val = 0;
  else if (val > (int)FRAMESIZE_UXGA)
    val = (int)FRAMESIZE_UXGA;
  bobbyLogf("Camera frame size set to %d.", val);
  if (ctx.sensor->pixformat == PIXFORMAT_JPEG)
    return ctx.sensor->set_framesize(ctx.sensor, (framesize_t)val);
  return 0;
}

static int handleAutoQualityCmd(CmdContext &ctx) {
  if (!strcmp(ctx.value, "1")) {
    setAdaptiveJpegQualityEnabled(true);
    return 0;
  }
  if (!strcmp(ctx.value, "0")) {
    setAdaptiveJpegQualityEnabled(false);
    return 0;
  }
  return -1;
}

static int handleFpsCmd(CmdContext &ctx) {
  int val = ctx.val;
  if (val < kMinStreamFps)
    val = kMinStreamFps;
  else if (val > kMaxStreamFps)
    val = kMaxStreamFps;
  streamTargetFps = (uint8_t)val;
  bobbyLogf("Stream target FPS set to %d.", val);
  return 0;
}

static int handleQualityCmd(CmdContext &ctx) {
  int val = ctx.val;
  if (val < 0)
    val = 0;
  else if (val > kMaxJpegQuality)
    val = kMaxJpegQuality;
  bobbyLogf("Requested camera JPEG quality set to %d.", val);
  setRequestedJpegQuality((uint8_t)val);
  return 0;
}

static int handleFlashCmd(CmdContext &ctx) {
  int val = ctx.val;
  if (val < 0)
    val = 0;
  else if (val > 255)
    val = 255;
  if (useArduinoLED) {
    // The Arduino drives the flash LED from its own 5 V rail; relay the
    // brightness over the robot serial link instead of driving the local
    // LED, which browns out the ESP32 supply above ~100/255.
    ctx.txdata[1] = kCmdFlash;
    ctx.txdata[2] = (byte)val;
    sendRobotPacket(ctx.txdata, 4);
  } else {
    // Ramp up in small steps to soften the current step on the supply rail;
    // turning the LED down can stay immediate.
    int currentDuty = (int)ledcRead(gpLed);
    while (currentDuty < val) {
      currentDuty = (val - currentDuty > kFlashRampStep) ? currentDuty + kFlashRampStep : val;
      ledcWrite(gpLed, currentDuty);
      delay(kFlashRampDelayMs);
    }
    ledcWrite(gpLed, val);
  }
  bobbyLogf("Flash LED set to %d.", val);
  return 0;
}

static int handleSpeedCmd(CmdContext &ctx) {
  int val = ctx.val;
  if (val > 255)
    val = 255;
  else if (val < 0)
    val = 0;
  ctx.txdata[1] = kCmdSpeed;
  ctx.txdata[2] = (byte)val;
  sendRobotPacket(ctx.txdata, 4);
  persistSpeed((uint8_t)val);
  return 0;
}

// Per-motor-group speed. The value packs the group mask in the high nibble
// and the speed in the low nibble is NOT enough (speed needs 0-255), so the
// value is instead "mask,speed" as decimal text: "5,180" = left side at 180.
//
// The Uno consumes this as two packets on the same command: mask first, then
// speed. See kBobbyCmdMotorGroup in BobbyProtocol.h for the mask bits.
static int handleMotorGroupCmd(CmdContext &ctx) {
  int mask = -1;
  int speed = -1;
  char *comma = strchr(ctx.value, ',');
  if (comma != NULL) {
    *comma = '\0';
    mask = atoi(ctx.value);
    speed = atoi(comma + 1);
  }
  if (mask < 0 || mask > 15 || speed < 0 || speed > 255) {
    return -1;
  }

  // Mask packet, then speed packet. The Uno latches the mask and applies it
  // when the speed arrives; a mask with no speed does nothing.
  ctx.txdata[1] = BobbyProtocol::kBobbyCmdMotorGroup;
  ctx.txdata[2] = (byte)mask;
  sendRobotPacket(ctx.txdata, 4);

  ctx.txdata[2] = (byte)speed;
  sendRobotPacket(ctx.txdata, 4);
  return 0;
}

static int handleServoCmd(CmdContext &ctx) {
  int val = ctx.val;
  if (val > 180)
    val = 180;
  else if (val < 0)
    val = 0;
  ctx.txdata[1] = kCmdServo;
  ctx.txdata[2] = (byte)val;
  sendRobotPacket(ctx.txdata, 4);
  persistServo((uint8_t)val);
  return 0;
}

static int handleModelCmd(CmdContext &ctx) {
  ctx.txdata[2] = 0;
  if (ctx.val == 2) {
    setManualMotionLease(false);
    ctx.txdata[1] = kCmdModel2;
    sendRobotPacket(ctx.txdata, 4);
  } else if (ctx.val == 3) {
    setManualMotionLease(false);
    ctx.txdata[1] = kCmdModel3;
    sendRobotPacket(ctx.txdata, 4);
  } else if (ctx.val == 4) {
    setManualMotionLease(false);
    ctx.txdata[1] = kCmdModel4;
    sendRobotPacket(ctx.txdata, 4);
  }
  return 0;
}

// /control?var=car&val=N maps N directly onto a direction or model command.
static const uint8_t kCarValues[] = {
  kDirForward,       // 1
  kDirTurnRight,     // 2
  kDirStop,          // 3
  kDirTurnLeft,      // 4
  kDirBackward,      // 5
  kDirTopLeft,       // 6
  kDirTopRight,      // 7
  kDirBottomLeft,    // 8
  kDirBottomRight,   // 9
  kDirClockwise,     // 10
  kCmdModel1,        // 11
  kCmdModel2,        // 12
  kCmdModel3,        // 13
  kCmdModel4,        // 14
  kDirContrarotate,  // 15
  kDirSlideRight,    // 16
  kDirSlideLeft,     // 17
};

static int handleCarCmd(CmdContext &ctx) {
  const int val = ctx.val;
  if (val == 3 || val == 11) {
    setManualMotionLease(false);
  } else if ((val >= 1 && val <= 10) || (val >= 15 && val <= 17)) {
    setManualMotionLease(true);
  }
  ctx.txdata[1] = kCmdModel1;
  if (val >= 1 && val <= (int)(sizeof(kCarValues) / sizeof(kCarValues[0]))) {
    ctx.txdata[2] = kCarValues[val - 1];
    sendRobotPacket(ctx.txdata, 4);
  }
  return 0;
}

static const struct {
  const char *name;
  CmdHandlerFn handler;
} kCmdTable[] = {
  { "lcd", handleLcdCmd },
  { "lcdtext", handleLcdTextCmd },
  { "framesize", handleFramesizeCmd },
  { "autoquality", handleAutoQualityCmd },
  { "fps", handleFpsCmd },
  { "quality", handleQualityCmd },
  { "flash", handleFlashCmd },
  { "speed", handleSpeedCmd },
  { "motorgroup", handleMotorGroupCmd },
  { "servo", handleServoCmd },
  { "model", handleModelCmd },
  { "car", handleCarCmd },
};

esp_err_t cmd_handler(httpd_req_t *req) {
  char *buf;
  byte txdata[4] = { 0xAB, 0, 0, 0xFF };
  size_t buf_len;
  char variable[32] = {
    0,
  };
  char value[128] = {
    0,
  };

  buf_len = httpd_req_get_url_query_len(req) + 1;
  if (buf_len > 1) {
    buf = (char *)malloc(buf_len);
    if (!buf) {
      httpd_resp_send_500(req);
      return ESP_FAIL;
    }
    if (httpd_req_get_url_query_str(req, buf, buf_len) == ESP_OK) {
      if (httpd_query_key_value(buf, "var", variable, sizeof(variable)) == ESP_OK && httpd_query_key_value(buf, "val", value, sizeof(value)) == ESP_OK) {
      } else {
        free(buf);
        httpd_resp_send_404(req);
        return ESP_FAIL;
      }
    } else {
      free(buf);
      httpd_resp_send_404(req);
      return ESP_FAIL;
    }
    free(buf);
  } else {
    httpd_resp_send_404(req);
    return ESP_FAIL;
  }

  CmdContext ctx;
  ctx.variable = variable;
  ctx.value = value;
  ctx.val = atoi(value);
  ctx.sensor = esp_camera_sensor_get();
  ctx.txdata = txdata;

  int res = -1;
  for (size_t i = 0; i < sizeof(kCmdTable) / sizeof(kCmdTable[0]); i++) {
    if (!strcmp(variable, kCmdTable[i].name)) {
      res = kCmdTable[i].handler(ctx);
      break;
    }
  }
  if (res == -1) {
    bobbyLogf("Rejected unknown control variable: %s", variable);
  }

  if (res) {
    return httpd_resp_send_500(req);
  }

  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  return httpd_resp_send(req, NULL, 0);
}

esp_err_t status_handler(httpd_req_t *req) {
  // Sized for the worst case: every numeric field at its maximum width plus
  // both distance sensors. The APPEND_JSON macro clamps regardless, but
  // truncation would produce invalid JSON, so keep real headroom.
  char json_response[384];

  sensor_t *s = esp_camera_sensor_get();
  bool wifiConnected = WiFi.status() == WL_CONNECTED;
  char *p = json_response;
  char *const end = json_response + sizeof(json_response);
  *p++ = '{';

  // Bounded appends: a future field must never overflow this buffer.
  // snprintf returns the untruncated length, so clamp after every write.
  #define APPEND_JSON(...)                        \
    do {                                          \
      if (p < end) {                              \
        int written = snprintf(p, end - p, __VA_ARGS__); \
        p += (written > 0) ? written : 0;         \
        if (p >= end) p = end - 1;                \
      }                                           \
    } while (0)

  APPEND_JSON("\"framesize\":%u,", s->status.framesize);
  APPEND_JSON("\"quality\":%u,", s->status.quality);
  APPEND_JSON("\"streamFps\":%u,", (unsigned)streamTargetFps);
  APPEND_JSON("\"autoquality\":%s,", getAdaptiveJpegQualityEnabled() ? "true" : "false");
  APPEND_JSON("\"weakLinkQuality\":%s,", getWeakLinkQualityActive() ? "true" : "false");
  APPEND_JSON("\"wifiConnected\":%s,\"rssi\":", wifiConnected ? "true" : "false");
  if (wifiConnected) {
    APPEND_JSON("%d", WiFi.RSSI());
  } else {
    APPEND_JSON("null");
  }
  APPEND_JSON(",\"bootCount\":%lu,\"resetReason\":%lu,\"uptimeMs\":%lu",
              (unsigned long)getFirmwareBootCount(),
              (unsigned long)getFirmwareResetReason(),
              (unsigned long)millis());
  APPEND_JSON(",\"channel\":%d,\"txPower\":%d",
              (int)WiFi.channel(), (int)WiFi.getTxPower());
  APPEND_JSON(",\"ultrasonicCm\":%u,\"ultrasonicAgeMs\":%lu",
              (unsigned)getUltrasonicDistanceCm(),
              (unsigned long)getUltrasonicAgeMillis());
  APPEND_JSON(",\"tofCm\":%u,\"tofAgeMs\":%lu,\"tofStatus\":%u,\"i2cScan\":%u",
              (unsigned)getTofDistanceCm(),
              (unsigned long)getTofAgeMillis(),
              (unsigned)getTofStatus(),
              (unsigned)getI2cScan());
  APPEND_JSON(",\"motorSpeed\":%u",
              (unsigned)getReportedSpeed());

  #undef APPEND_JSON

  *p++ = '}';
  *p = '\0';
  httpd_resp_set_type(req, "application/json");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  return httpd_resp_send(req, json_response, strlen(json_response));
}

