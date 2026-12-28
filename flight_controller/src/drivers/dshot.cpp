#include "dshot.h"

#include "../control/dshot_frame.h"

// Resolucion del RMT: 40 MHz -> 25 ns por tick.
static constexpr uint32_t kRmtHz = 40000000;

bool DshotOutput::begin(const int pins[4], uint16_t kbps) {
  // DShot: bit de periodo 1/kbps; '1' = 75 % en alto, '0' = 37.5 % en alto.
  bit_ = (uint16_t)(kRmtHz / (kbps * 1000u));
  t1h_ = (uint16_t)(bit_ * 3 / 4);
  t0h_ = (uint16_t)(bit_ * 3 / 8);

  for (int m = 0; m < 4; m++) {
    pins_[m] = pins[m];
    if (!rmtInit(pins_[m], RMT_TX_MODE, RMT_MEM_NUM_BLOCKS_1, kRmtHz)) return false;
    rmtSetEOT(pins_[m], LOW);  // la linea queda en bajo entre tramas
  }
  const uint16_t stop[4] = {0, 0, 0, 0};
  write(stop);
  return true;
}

void DshotOutput::write(const uint16_t values[4]) {
  for (int m = 0; m < 4; m++) {
    // Si la trama anterior no termino (no deberia a 1 kHz) se salta esta:
    // reescribir el buffer en uso corromperia la senal.
    if (!rmtTransmitCompleted(pins_[m])) {
      dropped_++;
      continue;
    }
    const uint16_t frame = dshot_frame(values[m], false);
    for (int b = 0; b < kBits; b++) {
      const bool one = frame & (0x8000 >> b);
      const uint16_t high = one ? t1h_ : t0h_;
      symbols_[m][b].level0 = 1;
      symbols_[m][b].duration0 = high;
      symbols_[m][b].level1 = 0;
      symbols_[m][b].duration1 = bit_ - high;
    }
    if (!rmtWriteAsync(pins_[m], symbols_[m], kBits)) dropped_++;
  }
}
