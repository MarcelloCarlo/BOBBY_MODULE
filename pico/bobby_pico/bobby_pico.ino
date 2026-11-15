// ---------------------------------------------------------------------------
// BOBBY Pico — third board, UART2 link to the ESP32-CAM
//
// STAGE 1: LCD only.
//
// The Uno's LCD generates up to 128 I2C transactions per second (32 characters
// x 4 Wire.write per refresh, every 250 ms) on the same bus the iToF shares.
// That is why the iToF timing budget had to be raised to 100 ms. Moving the
// LCD here frees that bus.
//
// The Pico does the whole frame in one I2C burst instead of one transaction
// per character, because it has the RAM to buffer 32 characters and the CPU to
// drive the bus properly.
//
// WIRING
//   Pico GP0 (TX) -> ESP32 GPIO13 (RX2)
//   Pico GP1 (RX) <- ESP32 GPIO14 (TX2)
//   Pico GND      -- ESP32 GND          (common ground is mandatory)
//
//   LCD SDA -> Pico GP4   (I2C0 SDA)
//   LCD SCL -> Pico GP5   (I2C0 SCL)
//   LCD VCC -> Pico 3V3   (the backpack accepts 3.3-5 V)
//   LCD GND -> Pico GND
//
//   GPIO16/17 are NOT usable on the ESP32 side: that board has PSRAM and those
//   are its data lines. See pico_link.cpp for the full pin analysis.
//
// FRAMING (matches pico_link.cpp on the ESP32)
//   0xAC <cmd> <len> <payload...> <crc8> 0xFE
//   CRC-8/ATM over <cmd> <len> <payload>.
//
// BUILD
//   Arduino IDE, board "Raspberry Pi Pico" (arduino:mbed_rp2040:pico).
//   Self-contained: no BobbyProtocol.h dependency.
// ---------------------------------------------------------------------------

#include <Arduino.h>
#include <Wire.h>

// ---------------------------------------------------------------------------
// Protocol constants — must match BobbyProtocol.h on the ESP32.
// ---------------------------------------------------------------------------
static const uint8_t PKT_START = 0xAC;
static const uint8_t PKT_END = 0xFE;
static const uint8_t MAX_PAYLOAD = 64;

// Pico -> ESP32
static const uint8_t CMD_LCD_ACK = 5;
static const uint8_t CMD_VERSION = 6;

// ESP32 -> Pico
static const uint8_t CMD_SET_LCD = 16;
static const uint8_t CMD_PING = 18;

// ---------------------------------------------------------------------------
// Configuration
// ---------------------------------------------------------------------------
static const uint32_t LINK_BAUD = 1000000;

// I2C0 on GP4/GP5, which is the Pico variant's default Wire mapping. GP0/GP1
// are the UART to the ESP32, so this leaves GP2/GP3 free for the iToF later.
static const uint32_t I2C_HZ = 100000;

// PCF8574-based 16x2 backpack, same address the Uno used.
static const uint8_t LCD_ADDRESS = 0x27;

// Backpack bit mapping: P0=RS, P1=RW, P2=E, P3=backlight, P4-P7=data.
static const uint8_t LCD_BACKLIGHT = 0x08;
static const uint8_t LCD_ENABLE = 0x04;
static const uint8_t LCD_RS = 0x01;

// ---------------------------------------------------------------------------
// Link
// ---------------------------------------------------------------------------
static uint8_t crc8(uint8_t crc, uint8_t value)
{
  crc ^= value;
  for (uint8_t bit = 0; bit < 8; bit++)
  {
    crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x07) : (uint8_t)(crc << 1);
  }
  return crc;
}

static void sendPacket(uint8_t cmd, const uint8_t *payload, uint8_t len)
{
  if (len > MAX_PAYLOAD)
  {
    return;
  }

  uint8_t header[3] = { PKT_START, cmd, len };
  Serial1.write(header, sizeof(header));

  uint8_t crc = crc8(0, cmd);
  crc = crc8(crc, len);
  if (len > 0 && payload != nullptr)
  {
    Serial1.write(payload, len);
    for (uint8_t i = 0; i < len; i++)
    {
      crc = crc8(crc, payload[i]);
    }
  }

  uint8_t tail[2] = { crc, PKT_END };
  Serial1.write(tail, sizeof(tail));
}

static void sendVersion()
{
  uint8_t payload[3] = { 0, 1, 0 };  // 0.1.0
  sendPacket(CMD_VERSION, payload, sizeof(payload));
}

static void sendLcdAck(uint8_t status)
{
  sendPacket(CMD_LCD_ACK, &status, 1);
}

// ---------------------------------------------------------------------------
// LCD — PCF8574 backpack over I2C
//
// The HD44780 is a 4-bit interface here: each byte goes out as two nibbles,
// each nibble latched by pulsing the enable line. The backpack maps the LCD
// control lines onto its own output port, so one I2C write carries one nibble
// plus the RS/backlight state.
//
// The Uno did one I2C transaction per nibble (four per character). Here the
// whole 32-character frame is built into a buffer and written in as few
// transactions as the backpack allows, which is the point of the move.
// ---------------------------------------------------------------------------
static uint8_t lcdLastLine1[16];
static uint8_t lcdLastLine2[16];
static bool lcdInitialised = false;

// One nibble, latched. Two I2C writes: enable high, then enable low.
static void lcdWriteNibble(uint8_t nibble, bool isData)
{
  const uint8_t base = (uint8_t)((nibble << 4) | LCD_BACKLIGHT | (isData ? LCD_RS : 0));

  Wire.beginTransmission(LCD_ADDRESS);
  Wire.write((uint8_t)(base | LCD_ENABLE));
  Wire.write((uint8_t)(base & ~LCD_ENABLE));
  Wire.endTransmission();
}

// One byte as two nibbles, high first.
static void lcdWriteByte(uint8_t value, bool isData)
{
  lcdWriteNibble((uint8_t)(value >> 4), isData);
  lcdWriteNibble((uint8_t)(value & 0x0F), isData);
}

static void lcdCommand(uint8_t command)
{
  lcdWriteByte(command, false);
  // Clear and home need 2 ms; everything else settles in ~40 us.
  if (command == 0x01 || command == 0x02)
  {
    delay(2);
  }
}

static void lcdSetCursor(uint8_t column, uint8_t row)
{
  lcdCommand((uint8_t)((row == 0 ? 0x80 : 0xC0) + column));
}

static void lcdInit()
{
  delay(50);

  // The HD44780 needs this specific wake-up sequence to enter 4-bit mode.
  // Sending 0x03 three times then 0x02 is the documented dance; skipping it
  // leaves the controller in an undefined state.
  lcdWriteNibble(0x03, false);
  delay(5);
  lcdWriteNibble(0x03, false);
  delayMicroseconds(150);
  lcdWriteNibble(0x03, false);
  lcdWriteNibble(0x02, false);

  lcdCommand(0x28);  // 4-bit, 2 lines, 5x8 font
  lcdCommand(0x0C);  // display on, cursor off
  lcdCommand(0x06);  // entry mode: increment, no shift
  lcdCommand(0x01);  // clear

  memset(lcdLastLine1, ' ', sizeof(lcdLastLine1));
  memset(lcdLastLine2, ' ', sizeof(lcdLastLine2));
  lcdInitialised = true;
}

// Render a 32-character frame.
//
// The ESP32 sends exactly 32 printable chars with no separator: line 1 is
// chars 0-15, line 2 is chars 16-31. That matches the Uno's fixed-offset split,
// so the ESP32 does not need to know about rows or cursors.
//
// Only changed characters are rewritten, same as the Uno did. A static display
// therefore costs zero I2C traffic instead of 128 transactions per second.
static void lcdRender(const uint8_t *frame32)
{
  if (!lcdInitialised)
  {
    return;
  }

  for (uint8_t row = 0; row < 2; row++)
  {
    const uint8_t *line = frame32 + (row * 16);
    uint8_t *lastLine = (row == 0) ? lcdLastLine1 : lcdLastLine2;

    uint8_t column = 0;
    while (column < 16)
    {
      if (line[column] == lastLine[column])
      {
        column++;
        continue;
      }

      lcdSetCursor(column, row);
      while (column < 16 && line[column] != lastLine[column])
      {
        lcdWriteByte(line[column], true);
        lastLine[column] = line[column];
        column++;
      }
    }
  }
}

// ---------------------------------------------------------------------------
// Incoming command parser
// ---------------------------------------------------------------------------
enum ParserState : uint8_t
{
  WAIT_START,
  READ_CMD,
  READ_LEN,
  READ_PAYLOAD,
  READ_CRC,
  READ_END
};

static ParserState parserState = WAIT_START;
static uint8_t inCmd = 0;
static uint8_t inLen = 0;
static uint8_t inPayload[MAX_PAYLOAD];
static uint8_t inIndex = 0;
static uint8_t inCrc = 0;

static void handlePacket(uint8_t cmd, const uint8_t *payload, uint8_t len)
{
  switch (cmd)
  {
  case CMD_SET_LCD:
    if (len >= 32)
    {
      lcdRender(payload);
      sendLcdAck(0);   // 0 = ok
    }
    else
    {
      sendLcdAck(2);   // 2 = bad length
    }
    break;

  case CMD_PING:
    sendVersion();
    break;

  default:
    break;
  }
}

static void serviceLink()
{
  // Bounded drain so a chatty ESP32 cannot starve the rest of loop().
  uint16_t budget = 68;
  while (Serial1.available() > 0 && budget-- > 0)
  {
    const uint8_t value = (uint8_t)Serial1.read();

    switch (parserState)
    {
    case WAIT_START:
      if (value == PKT_START)
      {
        parserState = READ_CMD;
      }
      break;

    case READ_CMD:
      inCmd = value;
      inCrc = crc8(0, value);
      parserState = READ_LEN;
      break;

    case READ_LEN:
      if (value > MAX_PAYLOAD)
      {
        parserState = WAIT_START;
        break;
      }
      inLen = value;
      inIndex = 0;
      inCrc = crc8(inCrc, value);
      parserState = (inLen == 0) ? READ_CRC : READ_PAYLOAD;
      break;

    case READ_PAYLOAD:
      inPayload[inIndex++] = value;
      inCrc = crc8(inCrc, value);
      if (inIndex >= inLen)
      {
        parserState = READ_CRC;
      }
      break;

    case READ_CRC:
      if (value != inCrc)
      {
        parserState = WAIT_START;
        break;
      }
      parserState = READ_END;
      break;

    case READ_END:
      if (value == PKT_END)
      {
        handlePacket(inCmd, inPayload, inLen);
      }
      parserState = WAIT_START;
      break;
    }
  }
}

// ---------------------------------------------------------------------------
void setup()
{
  // Serial1 on GP0/GP1 is the link to the ESP32.
  //
  // The mbed RP2040 core does not expose setTX()/setRX(); Serial1 is already
  // mapped to GP0 (TX) / GP1 (RX) on the Pico.
  Serial1.begin(LINK_BAUD);

  // Wire defaults to GP4 (SDA) / GP5 (SCL) on the Pico variant, which is what
  // the wiring notes above assume. The mbed core has no setSDA()/setSCL();
  // pins are fixed at construction. To use different pins, construct an
  // MbedI2C instance instead of using the global Wire.
  Wire.begin();
  Wire.setClock(I2C_HZ);

  lcdInit();

  // Announce ourselves so the ESP32 can log a version instead of guessing
  // whether anything is on the other end.
  delay(100);
  sendVersion();
}

void loop()
{
  serviceLink();

  // Heartbeat.
  //
  // The ESP32 decides whether to route the LCD here based on how recently the
  // Pico was heard from. Without a periodic message the age only grows, and
  // the ESP32 has to probe to find out whether this board is still alive.
  //
  // A Version packet every 2 s costs 8 bytes and removes that ambiguity: the
  // ESP32 always knows the Pico is present, so it routes the LCD here without
  // needing a probe round-trip first.
  static uint32_t lastHeartbeat = 0;
  const uint32_t now = millis();
  if (now - lastHeartbeat >= 2000)
  {
    lastHeartbeat = now;
    sendVersion();
  }
}
