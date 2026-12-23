#pragma once

// Shared serial protocol for the BOBBY robot.
//
// The ESP32-CAM and the Arduino Uno exchange 4-byte packets:
//
//     0xAB  <command>  <value>  0xFF
//
// The Arduino also streams microphone frames back to the ESP32:
//
//     0xA5  0x5A  <sequence>  <64 samples>  <crc8>
//
// Both sketches include this header so the two sides cannot drift apart.
// Names are prefixed to avoid colliding with the Servo class, the Arduino
// core, or the sketches' own local variables.

#include <stdint.h>

namespace BobbyProtocol
{

// ---------------------------------------------------------------------------
// Packet framing
// ---------------------------------------------------------------------------
constexpr uint8_t kBobbyPacketStart = 0xAB;
constexpr uint8_t kBobbyPacketEnd = 0xFF;
constexpr uint8_t kBobbyPacketSize = 4;

constexpr uint8_t kBobbyAudioSync1 = 0xA5;
constexpr uint8_t kBobbyAudioSync2 = 0x5A;

// ---------------------------------------------------------------------------
// Motor direction values (sent as the packet value byte)
// ---------------------------------------------------------------------------
constexpr uint8_t kBobbyDirForward = 163;
constexpr uint8_t kBobbyDirBackward = 92;
constexpr uint8_t kBobbyDirTurnLeft = 106;
constexpr uint8_t kBobbyDirTurnRight = 149;
constexpr uint8_t kBobbyDirTopLeft = 34;
constexpr uint8_t kBobbyDirBottomLeft = 72;
constexpr uint8_t kBobbyDirTopRight = 129;
constexpr uint8_t kBobbyDirBottomRight = 20;
constexpr uint8_t kBobbyDirStop = 0;
constexpr uint8_t kBobbyDirContrarotate = 83;
constexpr uint8_t kBobbyDirClockwise = 172;
// Mecanum lateral slide (X wheel pattern): FL/RR one way, FR/RL the other.
// Derived from the diagonal bytes' per-motor bits: FL back + FR fwd + RL fwd
// + RR back = 0b01100101 = 101 (slide right); its complement 154 slides left.
constexpr uint8_t kBobbyDirSlideRight = 101;
constexpr uint8_t kBobbyDirSlideLeft = 154;

// ---------------------------------------------------------------------------
// App protocol commands (source 1)
// ---------------------------------------------------------------------------
constexpr uint8_t kBobbyCmdModel1 = 25;
constexpr uint8_t kBobbyCmdModel2 = 26;
constexpr uint8_t kBobbyCmdModel3 = 27;
constexpr uint8_t kBobbyCmdModel4 = 28;
constexpr uint8_t kBobbyCmdSpeed = 29;
constexpr uint8_t kBobbyCmdServo = 30;
constexpr uint8_t kBobbyCmdLcdMode = 31;
constexpr uint8_t kBobbyCmdLcdTextBegin = 32;
constexpr uint8_t kBobbyCmdLcdTextChar = 33;
constexpr uint8_t kBobbyCmdLcdTextEnd = 34;
constexpr uint8_t kBobbyCmdFlash = 35;
// Arduino -> ESP32 telemetry: value byte is the ultrasonic distance in cm,
// clamped to 255. Sent as a normal 0xAB packet so the ESP32 parser can share
// the same framing as commands.
constexpr uint8_t kBobbyCmdUltrasonic = 36;
// Arduino -> ESP32 telemetry: value byte is the VL53L0X time-of-flight
// distance in cm, clamped to 255. 255 means "beyond range / invalid".
constexpr uint8_t kBobbyCmdToFDistance = 37;
// Arduino -> ESP32 telemetry: VL53L0X health, sent once at startup and then
// only on change. The value byte is a kBobbyTofStatus code.
//
// Without this the ESP32 can only see "no ToF packet ever arrived", which is
// indistinguishable between a missing sensor, a failed init(), and a wiring
// fault. That ambiguity is exactly what made the 2026-11-13 failure hard to
// diagnose from the web UI alone.
constexpr uint8_t kBobbyCmdTofStatus = 38;

// VL53L0X health codes (value byte of kBobbyCmdTofStatus).
constexpr uint8_t kBobbyTofAbsent = 0;    // init() failed: no sensor / XSHUT low
constexpr uint8_t kBobbyTofReady = 1;     // init() succeeded, readings flowing
constexpr uint8_t kBobbyTofTimingOut = 2; // init() ok but reads keep timing out

// Arduino -> ESP32 telemetry: I2C bus scan result, sent alongside the ToF
// status. The value byte is a bitmask so one packet carries both facts:
//   bit 0 (0x01) : a device acknowledged at 0x27 (the LCD)
//   bit 1 (0x02) : a device acknowledged at 0x29 (the VL53L0X)
//
// This is what distinguishes "the ToF is not wired/powered" from "the ToF is
// present but init() still failed", which the status code alone cannot.
constexpr uint8_t kBobbyCmdI2cScan = 39;

// Motor speed echo. The Uno reports its current speed value so the ESP32 can
// expose it on /status. This exists because the Uno's speed lives in RAM and
// reverts to its compile-time default on a brownout reset — the same reset
// that wipes the ESP32's settings. Without an echo, nothing notices the
// revert until the next session boundary, and the robot runs at the default
// (250) instead of the conservative speed the operator chose.
constexpr uint8_t kBobbyCmdSpeedEcho = 40;

// Per-motor-group speed control. The 4-bit mask selects which groups the
// speed byte applies to:
//
//   bit 0 (0x01) = front-left      bit 1 (0x02) = front-right
//   bit 2 (0x04) = rear-left       bit 3 (0x08) = rear-right
//
// The hardware has only two PWM channels (D5/D6), which map to the left and
// right sides, so groups on the same side share a speed. The mask still
// carries all four bits so the protocol does not need to change if a future
// board adds more PWM channels.
//
// This command is additive: it sets the speed for the selected groups and
// leaves the others untouched. The existing kBobbyCmdSpeed sets all four at
// once and remains the normal way to change speed.
constexpr uint8_t kBobbyCmdMotorGroup = 41;
constexpr uint8_t kBobbyI2cLcdPresent = 0x01;
constexpr uint8_t kBobbyI2cTofPresent = 0x02;

// ---------------------------------------------------------------------------
// Pico link (UART2 on the ESP32)
//
// The Raspberry Pi Pico is a third board that offloads subsystems the Uno
// cannot afford. It gets its own UART so the existing Uno link is untouched.
//
// Framing carries a length byte because the Pico link moves multi-byte
// payloads, unlike the Uno's single-value packets:
//
//     0xAC <cmd> <len> <payload...> <crc8> 0xFE
//
// 0xAC/0xFE are deliberately different from the Uno's 0xAB/0xFF so a byte from
// one link can never be parsed as a packet from the other.
// ---------------------------------------------------------------------------
constexpr uint8_t kBobbyPicoPacketStart = 0xAC;
constexpr uint8_t kBobbyPicoPacketEnd = 0xFE;
constexpr uint8_t kBobbyPicoMaxPayload = 64;

// Pico -> ESP32
constexpr uint8_t kBobbyPicoCmdLcdAck = 5;      // payload: 1 byte, 0 = ok
constexpr uint8_t kBobbyPicoCmdVersion = 6;     // payload: 3 bytes, major/minor/patch

// ESP32 -> Pico
constexpr uint8_t kBobbyPicoCmdSetLcd = 16;     // payload: 32 printable chars
constexpr uint8_t kBobbyPicoCmdPing = 18;       // payload: none, expects Version reply

// ---------------------------------------------------------------------------
// LCD display modes (value byte of kBobbyCmdLcdMode)
// ---------------------------------------------------------------------------
constexpr uint8_t kBobbyLcdModeWifi = 1;
constexpr uint8_t kBobbyLcdModeRobot = 2;
constexpr uint8_t kBobbyLcdModeText = 4;

// ---------------------------------------------------------------------------
// Browser protocol opcodes (source 2, 0x55-framed stream)
// ---------------------------------------------------------------------------
constexpr uint8_t kBobbyBrowserModel1Ctrl = 1;
constexpr uint8_t kBobbyBrowserServo = 2;
constexpr uint8_t kBobbyBrowserModel1 = 3;
constexpr uint8_t kBobbyBrowserModel4 = 4;
constexpr uint8_t kBobbyBrowserLed = 5;
constexpr uint8_t kBobbyBrowserModel2 = 6;
constexpr uint8_t kBobbyBrowserModel3 = 7;
constexpr uint8_t kBobbyBrowserMotorMove = 12;
constexpr uint8_t kBobbyBrowserSpeed = 13;

}  // namespace BobbyProtocol
