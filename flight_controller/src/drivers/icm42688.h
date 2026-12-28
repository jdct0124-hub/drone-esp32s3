// Driver minimo del ICM-42688-P por SPI: 1 kHz, gyro +-2000 dps,
// accel +-8 g, interrupcion de dato listo en INT1.
#pragma once
#include <Arduino.h>
#include <SPI.h>

#include "icm42688_decode.h"

class Icm42688 {
 public:
  // Devuelve false si el WHO_AM_I no coincide (cableado, CS o chip distinto).
  bool begin(SPIClass &spi, int cs_pin);
  bool read(ImuSample *out);
  uint8_t whoami() const { return whoami_; }

 private:
  uint8_t readReg(uint8_t reg);
  void writeReg(uint8_t reg, uint8_t value);
  void readBurst(uint8_t reg, uint8_t *buf, size_t len);

  SPIClass *spi_ = nullptr;
  int cs_ = -1;
  uint8_t whoami_ = 0;
};
