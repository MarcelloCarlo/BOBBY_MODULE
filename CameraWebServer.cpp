#include "WiFiGeneric.h"
#include "WiFiType.h"
#include "esp_system.h"
#include "esp_camera.h"
#include <WiFi.h>
#include <LittleFS.h>
#include "diagnostic_log.h"

// WiFi credentials live in secrets.h, which is gitignored. Copy
// secrets.example.h to secrets.h and fill in the real values.
#include "secrets.h"

// The AP and STA credentials are shared with 5.2_ESP32Cam_WIFI_Web.ino through
// secrets.h, so they are no longer duplicated here. These aliases keep the
// existing call sites readable.
const char *ssid = WIFI_AP_SSID;
const char *password = WIFI_AP_PASSWORD;
const char *sta_ssid = WIFI_STA_SSID;
const char *sta_password = WIFI_STA_PASSWORD;
const char *hostname = WIFI_HOSTNAME;

const int unflipImage = 0;
const int baseImageQuality = 14;

// Radio TX power. Reduced from WIFI_POWER_19_5dBm as a diagnostic load
// reduction while investigating brownout resets under streaming load
// (trade-off: lower throughput/range at weak signal). Toggle this value
// for TX-power A/B tests.
const wifi_power_t staTxPower = WIFI_POWER_19_5dBm;

// Set resolution
// FRAMESIZE_VGA,      // 640x480
// FRAMESIZE_SVGA,     // 800x600
// FRAMESIZE_XGA,      // 1024x768
// FRAMESIZE_HD,       // 1280x720
// FRAMESIZE_SXGA,     // 1280x1024
// FRAMESIZE_UXGA,     // 1600x1200
const framesize_t frameSize = FRAMESIZE_VGA;

const gainceiling_t ceilingGain = GAINCEILING_128X;

String wifi_name;

// Camera pinout for the GOOUUU ESP32-S3-CAM V1.5 (ESP32-S3-WROOM-1 N16R8).
//
// This is the CAMERA_MODEL_ESP32S3_EYE layout from the Arduino core's
// camera_pins.h. The board's own documentation states the camera pinout is
// identical to that model, so the values are taken from the core rather than
// guessed.
//
// The previous board was an AI-Thinker ESP32-CAM, whose pins were completely
// different (XCLK 0, SIOD 26, SIOC 27, Y2 5 ...). Those numbers are meaningless
// on the S3 and several of them are the octal PSRAM bus here, so leaving them
// would have crashed the board on the first camera access.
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

void startCameraServer();
bool CameraWebServer_init()
{

  if (!LittleFS.begin(false))
  {
    bobbyLog("LittleFS mount failed");
    return false;
  }

  camera_config_t config;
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

  // 20 MHz, not 16 MHz.
  //
  // The OV3660 on this board does not produce frames at 16 MHz: every capture
  // returns NULL and the driver logs "gdma_disconnect: no peripheral is
  // connected to the channel". Measured with a config sweep — all four 16 MHz
  // combinations failed (0/5 frames) and both 20 MHz combinations worked (5/5).
  // The old ESP32-CAM used 16 MHz, which is why this was carried over.
  config.xclk_freq_hz = 20000000;
  config.frame_size = frameSize;
  config.pixel_format = PIXFORMAT_JPEG; // for streaming
  // config.pixel_format = PIXFORMAT_RGB565; // for face detection/recognition
  config.grab_mode = CAMERA_GRAB_WHEN_EMPTY;
  config.fb_location = CAMERA_FB_IN_PSRAM;
  config.jpeg_quality = baseImageQuality;
  config.fb_count = 1;

  // if PSRAM IC present, init with UXGA resolution and higher JPEG quality
  //                      for larger pre-allocated frame buffer.
  if (config.pixel_format == PIXFORMAT_JPEG)
  {
    if (psramFound())
    {
      config.jpeg_quality = 12;
      config.fb_count = 2;
      config.grab_mode = CAMERA_GRAB_LATEST;
    }
    else
    {
      // Limit the frame size when PSRAM is not available
      config.frame_size = frameSize;
      config.fb_location = CAMERA_FB_IN_DRAM;
    }
  }
  else
  {
    // Best option for face detection/recognition
    config.frame_size = FRAMESIZE_240X240;
#if CONFIG_IDF_TARGET_ESP32S3
    config.fb_count = 2;
#endif
  }
  // camera init
  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK)
  {
    bobbyLogf("Camera init failed with error 0x%x", err);
    return false;
  }

  // Sensor Configs
  sensor_t *s = esp_camera_sensor_get();

  // drop down frame size for higher initial frame rate
  // s->set_framesize(s, FRAMESIZE_SXGA); //In Bytes:60000                 #9 (High)  1280x1024
  // s->set_framesize(s, FRAMESIZE_SVGA); //In Bytes:40000                   #7 (Med)  800x600
  // s->set_framesize(s, FRAMESIZE_QVGA); //In Bytes:10000                #4 (Low)  320x240
  s->set_framesize(s, frameSize);

  s->set_vflip(s, unflipImage); // Flip
  s->set_hmirror(s, 1);         // Mirror

  // The new sensor is so fucking dark as fuck
  s->set_gain_ctrl(s, 1);     // auto gain on
  s->set_exposure_ctrl(s, 1); // auto exposure on
  s->set_awb_gain(s, 1);      // Auto White Balance enable (0 or 1)
  // s->set_brightness(s, 1);
  //  s->set_gainceiling(s, ceilingGain);
  //  s->set_agc_gain(s, 25);
  //  s->set_brightness(s, 2);
  //  s->set_ae_level(s, 2);
  //  s->set_aec_value(s, 900);

  // WiFi Connection
  WiFi.mode(WIFI_AP_STA);
  // WiFi.mode(WIFI_MODE_AP);
  WiFi.setTxPower(staTxPower);

  WiFi.softAP(ssid, password, 5);

  WiFi.setHostname(hostname);
  WiFi.begin(sta_ssid, sta_password);

  startCameraServer();
  // WiFi.softAP(ssid, password);
  IPAddress miIP = WiFi.softAPIP();
  String apIp = miIP.toString();
  bobbyLogf("AP IP address: %s", apIp.c_str());
  return true;
}
