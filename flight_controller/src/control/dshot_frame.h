// Trama DShot: 11 bits de valor + 1 bit de telemetria + 4 bits de CRC.
// Valor 0 = motor parado; 1..47 = comandos especiales; 48..2047 = throttle.
#pragma once
#include <stdint.h>

static inline uint16_t dshot_frame(uint16_t value, bool telemetry) {
  const uint16_t v = (uint16_t)(((value & 0x07FF) << 1) | (telemetry ? 1 : 0));
  const uint16_t crc = (uint16_t)((v ^ (v >> 4) ^ (v >> 8)) & 0x0F);
  return (uint16_t)((v << 4) | crc);
}

// 0..1 -> 48..2047
static inline uint16_t dshot_throttle(float fraction) {
  if (fraction <= 0.0f) return 48;
  if (fraction >= 1.0f) return 2047;
  return (uint16_t)(48 + (uint16_t)(fraction * 1999.0f + 0.5f));
}
