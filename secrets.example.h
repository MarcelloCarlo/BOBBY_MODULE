#pragma once

// ---------------------------------------------------------------------------
// WiFi credentials — TEMPLATE
//
// Copy this file to `secrets.h` in the same folder and fill in the real
// values. `secrets.h` is gitignored, so the real credentials never enter the
// repository.
//
//     copy secrets.example.h secrets.h
//
// Both `5.2_ESP32Cam_WIFI_Web.ino` and `CameraWebServer.cpp` include
// `secrets.h`, so this is the single place credentials are defined. They used
// to be duplicated in both files, which meant changing the password in one
// place silently left the other stale.
//
// These are macros rather than `const char *` on purpose: a `const` at file
// scope has internal linkage in C++, so defining it in a header included by
// two translation units would create two separate copies. Macros have no
// linkage and cannot collide.
// ---------------------------------------------------------------------------

// Home / lab network the robot joins as a station (STA).
#define WIFI_STA_SSID "YOUR_WIFI_NAME"
#define WIFI_STA_PASSWORD "YOUR_WIFI_PASSWORD"

// Access point the robot creates for direct connection when out of range.
// The AP password must be at least 8 characters or softAP() will refuse it.
#define WIFI_AP_SSID "BOBBY-CAM"
#define WIFI_AP_PASSWORD "bobby1234"

// mDNS / DHCP hostname.
#define WIFI_HOSTNAME "SELENE-BOBBY"
