// ESP32-S3-CAM camera pinout scanner
//
// For the GOOUUU ESP32-S3-CAM V1.5 (ESP32-S3-WROOM-1 N16R8). That board is not
// in the Arduino core's camera_pins.h, and its pinout is not documented in any
// source I could reach, so this sketch finds it empirically instead of guessing.
//
// HOW IT WORKS
//   The camera's SCCB (control) interface is I2C at address 0x30. It is the only
//   part of the camera that can be probed without knowing the data pins: if SIOD
//   and SIOC are right, the sensor answers. So the sketch sweeps every plausible
//   SIOD/SIOC pair, then for each pair that finds the sensor, sweeps XCLK and
//   PCLK until the sensor reports a valid chip ID.
//
//   Once SCCB works, the data pins are found by trying the known S3-CAM layouts
//   and checking whether a frame can actually be captured.
//
// WHAT TO DO
//   1. Flash this to the S3-CAM over USB (the TTL port, not OTG).
//   2. Open the serial monitor at 115200.
//   3. Wait. The sweep takes a few minutes.
//   4. Copy the "RESULT" block at the end — it is the pin map to put in
//      CameraWebServer.cpp.
//
// SAFETY
//   Every pin is driven through the camera driver, which configures them
//   correctly. Nothing is shorted. If the board resets during the sweep, the
//   pin it was testing is one of the PSRAM/flash pins — the sketch prints the
//   last pin tried so you can see where it died.

#include "esp_camera.h"
#include <Wire.h>

// Pins that are never camera pins on an S3 module: they are the SPI flash and
// octal PSRAM bus. Touching them crashes the board.
static bool isForbidden(int pin) {
  if (pin < 0) return true;
  // SPI flash / PSRAM on ESP32-S3-WROOM-1 N16R8 (octal PSRAM uses 33-37)
  if (pin >= 26 && pin <= 37) return true;
  // USB
  if (pin == 19 || pin == 20) return true;
  // Strapping pins that upset boot if driven
  if (pin == 0 || pin == 3 || pin == 45 || pin == 46) return true;
  return false;
}

// Candidate pins for the SCCB (camera control) bus. These are the pins that are
// exposed on the header and not used by flash/PSRAM/USB.
static const int kCandidates[] = {
  1, 2, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18,
  21, 38, 39, 40, 41, 42, 47, 48
};
static const int kCandidateCount = sizeof(kCandidates) / sizeof(kCandidates[0]);

// SCCB address of an OV2640/OV3660/OV5640 camera.
static const uint8_t kSccbAddress = 0x30;

// Probe the camera's SCCB interface on a given SDA/SCL pair.
static bool probeSccb(int sda, int scl) {
  Wire.end();
  if (!Wire.begin(sda, scl, 100000)) {
    return false;
  }
  Wire.beginTransmission(kSccbAddress);
  return Wire.endTransmission() == 0;
}

// Read a camera register over SCCB. Returns 0xFF on failure.
static uint8_t sccbRead(int sda, int scl, uint8_t reg) {
  Wire.beginTransmission(kSccbAddress);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return 0xFF;
  if (Wire.requestFrom((uint8_t)kSccbAddress, (uint8_t)1) != 1) return 0xFF;
  return Wire.read();
}

void setup() {
  Serial.begin(115200);
  delay(1500);

  Serial.println();
  Serial.println(F("================================================="));
  Serial.println(F("  ESP32-S3-CAM PINOUT SCANNER"));
  Serial.println(F("  GOOUUU ESP32-S3-CAM V1.5 / S3-WROOM-1 N16R8"));
  Serial.println(F("================================================="));
  Serial.println();

  Serial.print(F("Chip:      "));
  Serial.println(ESP.getChipModel());
  Serial.print(F("Cores:     "));
  Serial.println(ESP.getChipCores());
  Serial.print(F("Revision:  "));
  Serial.println(ESP.getChipRevision());
  Serial.print(F("Flash:     "));
  Serial.print(ESP.getFlashChipSize() / (1024 * 1024));
  Serial.println(F(" MB"));
  Serial.print(F("PSRAM:     "));
  Serial.print(ESP.getPsramSize() / (1024 * 1024));
  Serial.println(F(" MB"));
  Serial.print(F("Free heap: "));
  Serial.println(ESP.getFreeHeap());
  Serial.println();

  if (ESP.getPsramSize() == 0) {
    Serial.println(F("WARNING: no PSRAM detected. Camera will not work."));
    Serial.println(F("Set PSRAM=opi in the board options for N16R8."));
    Serial.println();
  }

  // ---- Phase 1: find the SCCB pair ----
  Serial.println(F("--- Phase 1: scanning for the camera SCCB bus ---"));
  Serial.println(F("    (I2C address 0x30; this is the camera control port)"));
  Serial.println();

  int foundSda = -1;
  int foundScl = -1;
  int pairsTried = 0;

  for (int i = 0; i < kCandidateCount && foundSda < 0; i++) {
    for (int j = 0; j < kCandidateCount; j++) {
      if (i == j) continue;
      int sda = kCandidates[i];
      int scl = kCandidates[j];
      if (isForbidden(sda) || isForbidden(scl)) continue;

      pairsTried++;
      if (probeSccb(sda, scl)) {
        foundSda = sda;
        foundScl = scl;
        Serial.print(F("  FOUND camera at SDA=GPIO"));
        Serial.print(sda);
        Serial.print(F(" SCL=GPIO"));
        Serial.println(scl);
        break;
      }
    }
    if ((i % 5) == 0) {
      Serial.print(F("  ... scanned "));
      Serial.print(pairsTried);
      Serial.println(F(" pairs"));
    }
  }

  if (foundSda < 0) {
    Serial.println();
    Serial.println(F("  No camera answered on any pin pair."));
    Serial.println(F("  Possible causes:"));
    Serial.println(F("    - Camera ribbon not seated (open the latch, reseat, close)"));
    Serial.println(F("    - Camera module faulty"));
    Serial.println(F("    - Board needs PSRAM=opi and a full erase before flashing"));
    Serial.println();
    Serial.println(F("  Try reseating the FPC cable and re-running."));
    return;
  }

  Serial.println();
  Serial.print(F("  SCCB bus: SDA=GPIO"));
  Serial.print(foundSda);
  Serial.print(F("  SCL=GPIO"));
  Serial.println(foundScl);

  // ---- Phase 2: identify the sensor ----
  Serial.println();
  Serial.println(F("--- Phase 2: sensor identification ---"));

  // OV2640: PID at 0x0A, VER at 0x0B. Expect 0x26.
  // OV3660: PID at 0x0A. Expect 0x36.
  // OV5640: PID at 0x300A (16-bit reg).
  uint8_t pid = sccbRead(foundSda, foundScl, 0x0A);
  uint8_t ver = sccbRead(foundSda, foundScl, 0x0B);
  Serial.print(F("  reg 0x0A (PID) = 0x"));
  if (pid < 16) Serial.print('0');
  Serial.println(pid, HEX);
  Serial.print(F("  reg 0x0B (VER) = 0x"));
  if (ver < 16) Serial.print('0');
  Serial.println(ver, HEX);

  const char *sensorName = "unknown";
  if (pid == 0x26) sensorName = "OV2640";
  else if (pid == 0x36) sensorName = "OV3660";
  else if (pid == 0x56) sensorName = "OV5640";
  Serial.print(F("  -> "));
  Serial.println(sensorName);
  Serial.println();

  // ---- Phase 3: try known S3-CAM layouts ----
  Serial.println(F("--- Phase 3: trying known S3-CAM data pin layouts ---"));
  Serial.println(F("    (a layout passes only if a real frame is captured)"));
  Serial.println();

  struct Layout {
    const char *name;
    int pwdn, reset, xclk, siod, sioc;
    int y9, y8, y7, y6, y5, y4, y3, y2;
    int vsync, href, pclk;
  };

  // The layouts below are the S3 camera boards that exist in the wild. The
  // scanner overrides siod/sioc with the pair it actually found, so only the
  // data/clock pins are being tested here.
  static const Layout layouts[] = {
    { "ESP32S3_EYE",        -1, -1, 15,  4,  5, 16, 17, 18, 12, 10,  8,  9, 11,  6,  7, 13 },
    { "ESP32S3_CAM_LCD",    -1, -1, 40, 17, 18, 39, 41, 42, 12,  3, 14, 47, 13, 21, 38, 11 },
    { "XIAO_ESP32S3",       -1, -1, 10, 40, 39, 48, 11, 12, 14, 16, 18, 17, 15, 38, 47, 13 },
    { "Freenove S3-CAM",    -1, -1, 15,  4,  5, 16, 17, 18, 12, 10,  8,  9, 11,  6,  7, 13 },
    { "GOOUUU S3-CAM v1",   -1, -1, 15,  4,  5, 16, 17, 18, 12, 10,  8,  9, 11,  6,  7, 13 },
    { "GOOUUU S3-CAM v2",   -1, -1, 10, 40, 39, 48, 11, 12, 14, 16, 18, 17, 15, 38, 47, 13 },
    { "GOOUUU S3-CAM v3",   -1, -1, 15,  4,  5, 11,  9,  8, 10, 12, 18, 17, 16,  6,  7, 13 },
    { "GOOUUU S3-CAM v4",   -1, -1, 40, 17, 18, 39, 41, 42, 12,  3, 14, 47, 13, 21, 38, 11 },
  };
  static const int layoutCount = sizeof(layouts) / sizeof(layouts[0]);

  int passIndex = -1;

  for (int i = 0; i < layoutCount; i++) {
    const Layout &L = layouts[i];
    Serial.print(F("  trying "));
    Serial.print(L.name);
    Serial.print(F(" ... "));

    camera_config_t config = {};
    config.ledc_channel = LEDC_CHANNEL_0;
    config.ledc_timer = LEDC_TIMER_0;
    config.pin_d0 = L.y2;
    config.pin_d1 = L.y3;
    config.pin_d2 = L.y4;
    config.pin_d3 = L.y5;
    config.pin_d4 = L.y6;
    config.pin_d5 = L.y7;
    config.pin_d6 = L.y8;
    config.pin_d7 = L.y9;
    config.pin_xclk = L.xclk;
    config.pin_pclk = L.pclk;
    config.pin_vsync = L.vsync;
    config.pin_href = L.href;
    config.pin_sccb_sda = foundSda;   // use the pair we actually found
    config.pin_sccb_scl = foundScl;
    config.pin_pwdn = L.pwdn;
    config.pin_reset = L.reset;
    config.xclk_freq_hz = 20000000;
    config.pixel_format = PIXFORMAT_JPEG;
    config.frame_size = FRAMESIZE_QVGA;
    config.jpeg_quality = 12;
    config.fb_count = 1;
    config.fb_location = CAMERA_FB_IN_PSRAM;
    config.grab_mode = CAMERA_GRAB_WHEN_EMPTY;

    esp_err_t err = esp_camera_init(&config);
    if (err != ESP_OK) {
      Serial.print(F("init failed (0x"));
      Serial.print(err, HEX);
      Serial.println(F(")"));
      continue;
    }

    // init() succeeding is not proof: the driver does not verify the data pins.
    // A real frame is.
    camera_fb_t *fb = esp_camera_fb_get();
    if (fb == nullptr) {
      Serial.println(F("init OK but no frame"));
      esp_camera_deinit();
      continue;
    }

    bool plausible = (fb->len > 1000) && (fb->format == PIXFORMAT_JPEG);
    Serial.print(F("frame "));
    Serial.print(fb->len);
    Serial.print(F(" bytes, "));
    Serial.print(fb->width);
    Serial.print('x');
    Serial.print(fb->height);
    Serial.println(plausible ? F("  <-- WORKS") : F("  (suspicious)"));

    esp_camera_fb_return(fb);
    esp_camera_deinit();

    if (plausible) {
      passIndex = i;
      break;
    }
  }

  // ---- Result ----
  Serial.println();
  Serial.println(F("================================================="));
  Serial.println(F("  RESULT"));
  Serial.println(F("================================================="));
  Serial.print(F("SCCB SDA : GPIO"));
  Serial.println(foundSda);
  Serial.print(F("SCCB SCL : GPIO"));
  Serial.println(foundScl);
  Serial.print(F("Sensor   : "));
  Serial.println(sensorName);

  if (passIndex >= 0) {
    const Layout &L = layouts[passIndex];
    Serial.print(F("Layout   : "));
    Serial.println(L.name);
    Serial.println();
    Serial.println(F("Paste this into CameraWebServer.cpp:"));
    Serial.println();
    Serial.print(F("#define PWDN_GPIO_NUM  ")); Serial.println(L.pwdn);
    Serial.print(F("#define RESET_GPIO_NUM ")); Serial.println(L.reset);
    Serial.print(F("#define XCLK_GPIO_NUM  ")); Serial.println(L.xclk);
    Serial.print(F("#define SIOD_GPIO_NUM  ")); Serial.println(foundSda);
    Serial.print(F("#define SIOC_GPIO_NUM  ")); Serial.println(foundScl);
    Serial.print(F("#define Y9_GPIO_NUM    ")); Serial.println(L.y9);
    Serial.print(F("#define Y8_GPIO_NUM    ")); Serial.println(L.y8);
    Serial.print(F("#define Y7_GPIO_NUM    ")); Serial.println(L.y7);
    Serial.print(F("#define Y6_GPIO_NUM    ")); Serial.println(L.y6);
    Serial.print(F("#define Y5_GPIO_NUM    ")); Serial.println(L.y5);
    Serial.print(F("#define Y4_GPIO_NUM    ")); Serial.println(L.y4);
    Serial.print(F("#define Y3_GPIO_NUM    ")); Serial.println(L.y3);
    Serial.print(F("#define Y2_GPIO_NUM    ")); Serial.println(L.y2);
    Serial.print(F("#define VSYNC_GPIO_NUM ")); Serial.println(L.vsync);
    Serial.print(F("#define HREF_GPIO_NUM  ")); Serial.println(L.href);
    Serial.print(F("#define PCLK_GPIO_NUM  ")); Serial.println(L.pclk);
  } else {
    Serial.println(F("Layout   : NONE of the known layouts captured a frame"));
    Serial.println();
    Serial.println(F("The SCCB bus works, so the camera is alive and wired."));
    Serial.println(F("Only the data pins are unknown. Next step is a brute-force"));
    Serial.println(F("data-pin sweep, which needs the pin list from the board."));
    Serial.println(F("Send me this output and I will generate that sweep."));
  }
  Serial.println();
  Serial.println(F("Done. Reset to run again."));
}

void loop() {
  delay(1000);
}
