// Conversion de lecturas crudas del ADC a valores del protocolo.
// Portable: se prueba en el PC (tests/host).
#pragma once
#include <stdint.h>

#include "common/protocol.h"

static inline int32_t tx_clamp(int32_t v, int32_t lo, int32_t hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}

// raw en [raw_min, raw_max] -> [0, RC_THROTTLE_MAX]
static inline uint16_t tx_map_throttle(int32_t raw, int32_t raw_min, int32_t raw_max, bool invert) {
  if (raw_max <= raw_min) return 0;
  int32_t v = (raw - raw_min) * RC_THROTTLE_MAX / (raw_max - raw_min);
  v = tx_clamp(v, 0, RC_THROTTLE_MAX);
  return (uint16_t)(invert ? RC_THROTTLE_MAX - v : v);
}

// raw alrededor de center, +-span -> [-RC_STICK_MAX, RC_STICK_MAX]
static inline int16_t tx_map_stick(int32_t raw, int32_t center, int32_t span, bool invert) {
  if (span <= 0) return 0;
  int32_t v = (raw - center) * RC_STICK_MAX / span;
  v = tx_clamp(v, -RC_STICK_MAX, RC_STICK_MAX);
  return (int16_t)(invert ? -v : v);
}
