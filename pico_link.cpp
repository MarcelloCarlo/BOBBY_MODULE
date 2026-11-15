// ---------------------------------------------------------------------------
// Pico link — UART2 on the ESP32
//
// The Raspberry Pi Pico is a third board that offloads subsystems the Uno
// cannot afford. This file currently implements only the LCD: the Uno's LCD
// generates up to 128 I2C transactions per second on the bus the iToF shares,
// which is why the iToF timing budget had to be raised to 100 ms. Moving the
// LCD to the Pico frees that bus.
//
// The Pico gets its own UART so the existing Uno link on UART0 is untouched.
//
// PIN CHOICE — THIS IS THE PART THAT BROKE AN EARLIER ATTEMPT
//   An earlier version used GPIO16 (RX). That bootlooped the board with no
//   Pico attached. The cause: this ESP32-CAM has PSRAM, and GPIO16/17 are the
//   PSRAM data lines. Driving GPIO16 as a UART RX corrupts the PSRAM
//   interface, and because the camera framebuffer is allocated in PSRAM
//   (CAMERA_FB_IN_PSRAM), the failure cascades into a panic and reset.
//
//   PSRAM presence is confirmed at runtime: /status reports quality 12, which
//   is the value only the psramFound() branch sets (baseImageQuality is 14).
//
//   Safe pins after excluding PSRAM (16,17), SPI flash (6-11), strapping
//   (0,2,12,15), the camera (5,18,19,21,22,23,25,26,27,32,34-36,39), the flash
//   LED (4) and UART0 (1,3):
//
//     GPIO 13  free, no strapping, no PSRAM   -> RX2
//     GPIO 14  free, no strapping, no PSRAM   -> TX2
//     GPIO 33  free, kept as a spare
//
// THREADING
//   The parser runs from loop() and writes into volatile globals guarded by
//   picoMux, because /status is served from the HTTP task.
// ---------------------------------------------------------------------------

#include <Arduino.h>
#include <BobbyProtocol.h>
#include "diagnostic_log.h"

static const int kPicoRxPin = 13;   // ESP32 RX2 <- Pico TX
static const int kPicoTxPin = 14;   // ESP32 TX2 -> Pico RX
static const uint32_t kPicoBaud = 1000000;

// Latest values reported by the Pico.
portMUX_TYPE picoMux = portMUX_INITIALIZER_UNLOCKED;
volatile uint8_t picoLcdAck = 255;      // 255 = never reported
volatile uint32_t picoLastRxMillis = 0;
volatile uint32_t picoPacketsOk = 0;
volatile uint32_t picoPacketsBad = 0;

// Parser state.
enum PicoParserState : uint8_t
{
  PICO_WAIT_START,
  PICO_READ_CMD,
  PICO_READ_LEN,
  PICO_READ_PAYLOAD,
  PICO_READ_CRC,
  PICO_READ_END
};

static PicoParserState picoParserState = PICO_WAIT_START;
static uint8_t picoCmd = 0;
static uint8_t picoLen = 0;
static uint8_t picoPayload[BobbyProtocol::kBobbyPicoMaxPayload];
static uint8_t picoPayloadIndex = 0;
static uint8_t picoCrc = 0;

// CRC-8/ATM, polynomial 0x07, init 0. Matches updateAudioCrc() in the Uno
// sketch so both links use the same check.
static uint8_t picoCrc8(uint8_t crc, uint8_t value)
{
  crc ^= value;
  for (uint8_t bit = 0; bit < 8; bit++)
  {
    crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x07) : (uint8_t)(crc << 1);
  }
  return crc;
}

// Forward declarations: picoIsAlive() below calls these, but they are defined
// further down with the rest of the link code.
void picoPing();
uint32_t getPicoAgeMillis();

void setupPicoLink()
{
  Serial2.begin(kPicoBaud, SERIAL_8N1, kPicoRxPin, kPicoTxPin);
  bobbyLogf("Pico link on UART2 (RX=GPIO%d TX=GPIO%d) at %u baud.",
            kPicoRxPin, kPicoTxPin, (unsigned)kPicoBaud);
}

// Send a command to the Pico. Fire-and-forget: the Pico acknowledges the LCD
// command, and a missing ack is visible in /status rather than blocking here.
bool picoSend(uint8_t cmd, const uint8_t *payload, uint8_t len)
{
  if (len > BobbyProtocol::kBobbyPicoMaxPayload)
  {
    return false;
  }

  uint8_t header[3] = { BobbyProtocol::kBobbyPicoPacketStart, cmd, len };
  Serial2.write(header, sizeof(header));

  uint8_t crc = picoCrc8(0, cmd);
  crc = picoCrc8(crc, len);
  if (len > 0 && payload != nullptr)
  {
    Serial2.write(payload, len);
    for (uint8_t i = 0; i < len; i++)
    {
      crc = picoCrc8(crc, payload[i]);
    }
  }

  uint8_t tail[2] = { crc, BobbyProtocol::kBobbyPicoPacketEnd };
  Serial2.write(tail, sizeof(tail));
  return true;
}

// Push a 32-character frame to the Pico's LCD.
//
// Exactly 32 printable chars, matching the Uno's fixed-offset split: the Pico
// does the two-line layout itself, so the ESP32 does not need to know about
// rows or cursors.
void picoSetLcd(const char *text32)
{
  uint8_t payload[32];
  for (uint8_t i = 0; i < 32; i++)
  {
    char c = text32[i];
    payload[i] = (c >= 32 && c <= 126) ? (uint8_t)c : (uint8_t)' ';
  }
  picoSend(BobbyProtocol::kBobbyPicoCmdSetLcd, payload, sizeof(payload));
}

// Is the Pico alive?
//
// A single "last packet age" test deadlocks: the Pico only speaks when spoken
// to (after its boot Version), so if the gate closes it never receives a frame,
// never replies, and the age only grows. The gate can then never reopen.
//
// The fix is to treat "never heard from" and "heard from long ago" as reasons
// to PROBE rather than to give up. A ping costs 5 bytes and the Pico answers
// with a Version packet, which refreshes the age.
//
// Returns true when the Pico is believed alive.
bool picoIsAlive()
{
  const uint32_t age = getPicoAgeMillis();

  // Never heard from at all: probe, but do not claim it is alive yet.
  if (age == 0xFFFFFFFFu)
  {
    picoPing();
    return false;
  }

  // Heard from recently: definitely alive.
  if (age < 3000)
  {
    return true;
  }

  // Stale. Probe and keep using the Uno for this frame; the reply will
  // refresh the age so the next frame goes to the Pico.
  picoPing();
  return false;
}

void picoPing()
{
  picoSend(BobbyProtocol::kBobbyPicoCmdPing, nullptr, 0);
}

// Drain UART2 and update the shared telemetry.
void servicePicoLink()
{
  while (Serial2.available() > 0)
  {
    const uint8_t value = (uint8_t)Serial2.read();

    switch (picoParserState)
    {
    case PICO_WAIT_START:
      if (value == BobbyProtocol::kBobbyPicoPacketStart)
      {
        picoParserState = PICO_READ_CMD;
      }
      break;

    case PICO_READ_CMD:
      picoCmd = value;
      picoCrc = picoCrc8(0, value);
      picoParserState = PICO_READ_LEN;
      break;

    case PICO_READ_LEN:
      if (value > BobbyProtocol::kBobbyPicoMaxPayload)
      {
        // Implausible length: the frame is corrupt, resynchronise rather than
        // reading a huge payload into a fixed buffer.
        picoParserState = PICO_WAIT_START;
        break;
      }
      picoLen = value;
      picoPayloadIndex = 0;
      picoCrc = picoCrc8(picoCrc, value);
      picoParserState = (picoLen == 0) ? PICO_READ_CRC : PICO_READ_PAYLOAD;
      break;

    case PICO_READ_PAYLOAD:
      picoPayload[picoPayloadIndex++] = value;
      picoCrc = picoCrc8(picoCrc, value);
      if (picoPayloadIndex >= picoLen)
      {
        picoParserState = PICO_READ_CRC;
      }
      break;

    case PICO_READ_CRC:
      if (value != picoCrc)
      {
        portENTER_CRITICAL(&picoMux);
        picoPacketsBad++;
        portEXIT_CRITICAL(&picoMux);
        picoParserState = PICO_WAIT_START;
        break;
      }
      picoParserState = PICO_READ_END;
      break;

    case PICO_READ_END:
      if (value == BobbyProtocol::kBobbyPicoPacketEnd)
      {
        portENTER_CRITICAL(&picoMux);
        picoPacketsOk++;
        picoLastRxMillis = millis();

        switch (picoCmd)
        {
        case BobbyProtocol::kBobbyPicoCmdLcdAck:
          if (picoLen >= 1)
            picoLcdAck = picoPayload[0];
          break;

        default:
          // Unknown command: counted as OK because the frame itself was valid.
          break;
        }
        portEXIT_CRITICAL(&picoMux);
      }
      else
      {
        portENTER_CRITICAL(&picoMux);
        picoPacketsBad++;
        portEXIT_CRITICAL(&picoMux);
      }
      picoParserState = PICO_WAIT_START;
      break;
    }
  }
}

// Accessors for /status.
uint8_t getPicoLcdAck()
{
  portENTER_CRITICAL(&picoMux);
  const uint8_t value = picoLcdAck;
  portEXIT_CRITICAL(&picoMux);
  return value;
}

uint32_t getPicoAgeMillis()
{
  portENTER_CRITICAL(&picoMux);
  const uint32_t last = picoLastRxMillis;
  portEXIT_CRITICAL(&picoMux);
  return last == 0 ? 0xFFFFFFFFu : (millis() - last);
}

uint32_t getPicoPacketsOk()
{
  portENTER_CRITICAL(&picoMux);
  const uint32_t value = picoPacketsOk;
  portEXIT_CRITICAL(&picoMux);
  return value;
}

uint32_t getPicoPacketsBad()
{
  portENTER_CRITICAL(&picoMux);
  const uint32_t value = picoPacketsBad;
  portEXIT_CRITICAL(&picoMux);
  return value;
}
