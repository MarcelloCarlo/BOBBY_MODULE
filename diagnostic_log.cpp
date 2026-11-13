#include "diagnostic_log.h"

#include <Arduino.h>
#include <esp_log.h>
#include <freertos/FreeRTOS.h>
#include <freertos/portmacro.h>
#include <stdio.h>
#include <string.h>

namespace
{
constexpr uint32_t kLogCapacity = 24;
constexpr size_t kFormattedLogSize = 192;

BobbyLogEntry logEntries[kLogCapacity] = {};
uint32_t latestSequence = 0;
portMUX_TYPE logMux = portMUX_INITIALIZER_UNLOCKED;

void storeLine(const char *line)
{
  if (line == nullptr || line[0] == '\0')
    return;

  BobbyLogEntry entry = {};
  entry.uptimeMs = millis();
  size_t length = 0;
  while (line[length] != '\0' && length < sizeof(entry.message) - 1)
  {
    unsigned char character = static_cast<unsigned char>(line[length]);
    entry.message[length] = character < 0x20 ? ' ' : static_cast<char>(character);
    length++;
  }
  entry.message[length] = '\0';

  portENTER_CRITICAL(&logMux);
  entry.sequence = latestSequence + 1;
  if (entry.sequence == 0)
    entry.sequence = 1;
  latestSequence = entry.sequence;
  logEntries[entry.sequence % kLogCapacity] = entry;
  portEXIT_CRITICAL(&logMux);
}

void storeFormattedText(const char *text)
{
  char line[sizeof(BobbyLogEntry::message)] = {};
  size_t lineLength = 0;
  bool inEscapeSequence = false;

  for (const unsigned char *cursor = reinterpret_cast<const unsigned char *>(text);
       *cursor != '\0';
       cursor++)
  {
    unsigned char character = *cursor;
    if (inEscapeSequence)
    {
      if ((character >= 'A' && character <= 'Z') ||
          (character >= 'a' && character <= 'z'))
      {
        inEscapeSequence = false;
      }
      continue;
    }

    if (character == 0x1B)
    {
      inEscapeSequence = true;
      continue;
    }
    if (character == '\r')
      continue;
    if (character == '\n')
    {
      line[lineLength] = '\0';
      storeLine(line);
      lineLength = 0;
      continue;
    }
    if (lineLength < sizeof(line) - 1)
      line[lineLength++] = static_cast<char>(character);
  }

  if (lineLength > 0)
  {
    line[lineLength] = '\0';
    storeLine(line);
  }
}
}

void beginBobbyLogCapture()
{
  esp_log_set_vprintf(bobbyLogVprintf);
}

void bobbyLog(const char *message)
{
  bobbyLogf("%s", message == nullptr ? "" : message);
}

void bobbyLogf(const char *format, ...)
{
  char formatted[kFormattedLogSize];
  va_list args;
  va_start(args, format);
  int length = vsnprintf(formatted, sizeof(formatted), format, args);
  va_end(args);

  if (length > 0)
    storeFormattedText(formatted);
}

int bobbyLogVprintf(const char *format, va_list args)
{
  char formatted[kFormattedLogSize];
  int length = vsnprintf(formatted, sizeof(formatted), format, args);
  if (length > 0)
    storeFormattedText(formatted);
  return length;
}

void bobbyGetLogBounds(uint32_t *oldestSequence, uint32_t *latest)
{
  if (oldestSequence == nullptr || latest == nullptr)
    return;

  portENTER_CRITICAL(&logMux);
  *latest = latestSequence;
  *oldestSequence = latestSequence == 0
                        ? 0
                        : (latestSequence >= kLogCapacity
                               ? latestSequence - kLogCapacity + 1
                               : 1);
  portEXIT_CRITICAL(&logMux);
}

bool bobbyGetLogEntry(uint32_t sequence, BobbyLogEntry *entry)
{
  if (sequence == 0 || entry == nullptr)
    return false;

  bool found = false;
  portENTER_CRITICAL(&logMux);
  const BobbyLogEntry &candidate = logEntries[sequence % kLogCapacity];
  if (candidate.sequence == sequence)
  {
    *entry = candidate;
    found = true;
  }
  portEXIT_CRITICAL(&logMux);
  return found;
}
