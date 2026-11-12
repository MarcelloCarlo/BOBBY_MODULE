#pragma once

#include <stdarg.h>
#include <stdint.h>

struct BobbyLogEntry
{
  uint32_t sequence;
  uint32_t uptimeMs;
  char message[160];
};

void beginBobbyLogCapture();
void bobbyLog(const char *message);
void bobbyLogf(const char *format, ...);
int bobbyLogVprintf(const char *format, va_list args);
void bobbyGetLogBounds(uint32_t *oldestSequence, uint32_t *latestSequence);
bool bobbyGetLogEntry(uint32_t sequence, BobbyLogEntry *entry);
