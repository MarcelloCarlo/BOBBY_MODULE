// ESP32-S3-CAM camera config sweep
//
// The camera hardware is fine: a minimal test captured frames at QVGA with
// fb_count=1 and CAMERA_GRAB_WHEN_EMPTY. The main firmware reports
// "Camera capture failed" (fb_get returns NULL) with the same pins, so the
// difference must be in the camera_config_t it uses.
//
// The main firmware differs in four ways:
//   frame_size  = FRAMESIZE_VGA        (test used QVGA)
//   fb_count    = 2                    (test used 1)
//   grab_mode   = CAMERA_GRAB_LATEST   (test used CAMERA_GRAB_WHEN_EMPTY)
//   xclk_freq   = 16 MHz               (test used 20 MHz)
//
// This sketch tries each combination and reports which ones actually deliver
// frames, so the fix is measured rather than guessed.
//
// NOTE: the sensor on this board is an OV3660 (PID 0x3660), not the OV2640 the
// product listing suggests. That matters for resolution limits and for any
// OV2640-specific register writes.

#include "esp_camera.h"

#define PWDN_GPIO_NUM -1
#define RESET_GPIO_NUM -1
#define XCLK_GPIO_NUM 15
#define SIOD_GPIO_NUM 4
#define SIOC_GPIO_NUM 5
#define Y9_GPIO_NUM 16
#define Y8_GPIO_NUM 17
#define Y7_GPIO_NUM 18
#define Y6_GPIO_NUM 12
#define Y5_GPIO_NUM 10
#define Y4_GPIO_NUM 8
#define Y3_GPIO_NUM 9
#define Y2_GPIO_NUM 11
#define VSYNC_GPIO_NUM 6
#define HREF_GPIO_NUM 7
#define PCLK_GPIO_NUM 13

struct Trial {
  const char *name;
  framesize_t frameSize;
  uint8_t fbCount;
  camera_grab_mode_t grabMode;
  int xclkHz;
};

static const Trial kTrials[] = {
  { "QVGA fb1 WHEN_EMPTY 20MHz", FRAMESIZE_QVGA, 1, CAMERA_GRAB_WHEN_EMPTY, 20000000 },
  { "VGA  fb1 WHEN_EMPTY 16MHz", FRAMESIZE_VGA,  1, CAMERA_GRAB_WHEN_EMPTY, 16000000 },
  { "VGA  fb2 LATEST     16MHz", FRAMESIZE_VGA,  2, CAMERA_GRAB_LATEST,     16000000 },
  { "VGA  fb2 WHEN_EMPTY 16MHz", FRAMESIZE_VGA,  2, CAMERA_GRAB_WHEN_EMPTY, 16000000 },
  { "VGA  fb1 LATEST     16MHz", FRAMESIZE_VGA,  1, CAMERA_GRAB_LATEST,     16000000 },
  { "VGA  fb2 LATEST     20MHz", FRAMESIZE_VGA,  2, CAMERA_GRAB_LATEST,     20000000 },
};
static const int kTrialCount = sizeof(kTrials) / sizeof(kTrials[0]);

static bool runTrial(const Trial &t) {
  Serial.print(F("  "));
  Serial.print(t.name);
  Serial.print(F(" ... "));

  camera_config_t config = {};
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer = LEDC_TIMER_0;
  config.pin_d0 = Y2_GPIO_NUM;
  config.pin_d1 = Y3_GPIO_NUM;
  config.pin_d2 = Y4_GPIO_NUM;
  config.pin_d3 = Y5_GPIO_NUM;
  config.pin_d4 = Y6_GPIO_NUM;
  config.pin_d5 = Y7_GPIO_NUM;
  config.pin_d6 = Y8_GPIO_NUM;
  config.pin_d7 = Y9_GPIO_NUM;
  config.pin_xclk = XCLK_GPIO_NUM;
  config.pin_pclk = PCLK_GPIO_NUM;
  config.pin_vsync = VSYNC_GPIO_NUM;
  config.pin_href = HREF_GPIO_NUM;
  config.pin_sccb_sda = SIOD_GPIO_NUM;
  config.pin_sccb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn = PWDN_GPIO_NUM;
  config.pin_reset = RESET_GPIO_NUM;
  config.xclk_freq_hz = t.xclkHz;
  config.pixel_format = PIXFORMAT_JPEG;
  config.frame_size = t.frameSize;
  config.jpeg_quality = 12;
  config.fb_count = t.fbCount;
  config.fb_location = CAMERA_FB_IN_PSRAM;
  config.grab_mode = t.grabMode;

  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    Serial.print(F("init FAILED 0x"));
    Serial.println(err, HEX);
    return false;
  }

  // Give the driver a moment to fill its buffers before the first grab.
  delay(300);

  int ok = 0;
  uint32_t lastLen = 0;
  for (int i = 0; i < 5; i++) {
    camera_fb_t *fb = esp_camera_fb_get();
    if (fb != nullptr) {
      ok++;
      lastLen = fb->len;
      esp_camera_fb_return(fb);
    }
    delay(150);
  }

  esp_camera_deinit();

  Serial.print(ok);
  Serial.print(F("/5 frames"));
  if (ok > 0) {
    Serial.print(F("  last="));
    Serial.print(lastLen);
    Serial.print(F(" B"));
  }
  Serial.println(ok == 5 ? F("   <-- WORKS") : F(""));
  return ok == 5;
}

void setup() {
  Serial.begin(115200);
  delay(2000);

  Serial.println();
  Serial.println(F("================================================"));
  Serial.println(F("  ESP32-S3-CAM CAMERA CONFIG SWEEP"));
  Serial.println(F("================================================"));
  Serial.print(F("PSRAM: "));
  Serial.print(ESP.getPsramSize() / (1024 * 1024));
  Serial.println(F(" MB"));
  Serial.println();

  int best = -1;
  for (int i = 0; i < kTrialCount; i++) {
    if (runTrial(kTrials[i]) && best < 0) {
      best = i;
    }
  }

  Serial.println();
  Serial.println(F("--- RESULT ---"));
  if (best >= 0) {
    Serial.print(F("First working config: "));
    Serial.println(kTrials[best].name);
    Serial.println();
    Serial.println(F("Use these values in CameraWebServer.cpp:"));
    Serial.print(F("  frameSize  = "));
    Serial.println(kTrials[best].frameSize);
    Serial.print(F("  fb_count   = "));
    Serial.println(kTrials[best].fbCount);
    Serial.print(F("  grab_mode  = "));
    Serial.println(kTrials[best].grabMode == CAMERA_GRAB_LATEST ? F("CAMERA_GRAB_LATEST") : F("CAMERA_GRAB_WHEN_EMPTY"));
    Serial.print(F("  xclk_freq  = "));
    Serial.println(kTrials[best].xclkHz);
  } else {
    Serial.println(F("No config delivered frames. The camera worked in the"));
    Serial.println(F("minimal test, so something else is interfering."));
  }
  Serial.println();
  Serial.println(F("Done. Reset to run again."));
}

void loop() {
  delay(1000);
}
