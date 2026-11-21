#pragma once

// Internal declarations shared between the web server translation units:
//   app_httpd.cpp        - server setup, camera capture/stream, assets
//   control_handlers.cpp - /control command dispatch and /status
//
// Nothing here is part of the public sketch API; it exists only so the two
// .cpp files can see each other's handlers.

#include "esp_http_server.h"
#include "esp_camera.h"
#include <stdint.h>

// ---------------------------------------------------------------------------
// Stream pacing (defined in app_httpd.cpp, read by the /control handler)
// ---------------------------------------------------------------------------
extern volatile uint8_t streamTargetFps;
constexpr uint8_t kDefaultStreamFps = 15;
constexpr uint8_t kMinStreamFps = 1;
constexpr uint8_t kMaxStreamFps = 30;

// ---------------------------------------------------------------------------
// Flash LED soft-start ramp
// ---------------------------------------------------------------------------
constexpr int kFlashRampStep = 16;
constexpr int kFlashRampDelayMs = 4;
constexpr int kMaxJpegQuality = 63;  // matches the web UI slider range

// Last brightness written to the local LED when useArduinoLED is false.
//
// The old code read this back from the LEDC peripheral with ledcRead(). On the
// S3-CAM the onboard LED is an addressable NeoPixel driven by neopixelWrite(),
// which has no readable state, so the value is tracked here instead.
extern int lastLocalLedDuty;

// ---------------------------------------------------------------------------
// Handlers registered by startCameraServer()
// ---------------------------------------------------------------------------
esp_err_t cmd_handler(httpd_req_t *req);
esp_err_t status_handler(httpd_req_t *req);
