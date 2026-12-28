// Salida DShot a 4 ESC usando los 4 canales RMT de transmision del ESP32-S3.
#pragma once
#include <Arduino.h>

class DshotOutput {
 public:
  bool begin(const int pins[4], uint16_t kbps);
  // value: 0 = parado, 48..2047 = throttle. No bloquea: la trama (~27 us a
  // DShot600) sale por hardware mientras la CPU sigue con el lazo.
  void write(const uint16_t values[4]);
  uint32_t dropped() const { return dropped_; }

 private:
  static constexpr int kBits = 16;
  int pins_[4] = {-1, -1, -1, -1};
  // Los buffers deben vivir mientras el RMT los transmite: miembros, no pila.
  rmt_data_t symbols_[4][kBits];
  uint16_t t1h_ = 0, t0h_ = 0, bit_ = 0;
  uint32_t dropped_ = 0;
};
