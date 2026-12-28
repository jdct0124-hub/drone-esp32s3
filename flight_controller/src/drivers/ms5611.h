// Driver del barometro MS5611 por I2C (modulo GY-63 o similar).
// Una tarea propia hace las conversiones (OSR 4096, ~9 ms cada una):
// temperatura y presion alternadas -> una muestra nueva cada ~20 ms (50 Hz).
// El lazo de vuelo solo lee la ultima muestra; nunca espera al I2C.
#pragma once
#include <Arduino.h>
#include <Wire.h>

#include "ms5611_math.h"

class Ms5611 {
 public:
  // Reset + lectura de PROM + CRC. false si el chip no responde o la PROM es invalida.
  bool begin(TwoWire &wire, uint8_t addr);
  void startTask();
  // Copia la ultima lectura. seq cambia con cada muestra nueva.
  bool latest(BaroRaw *out, uint32_t *seq);

 private:
  static void taskEntry(void *self);
  void run();
  bool command(uint8_t cmd);
  bool readAdc(uint32_t *value);
  bool convert(uint8_t conv_cmd, uint32_t *value);

  TwoWire *wire_ = nullptr;
  uint8_t addr_ = 0x77;
  BaroRaw raw_ = {};
  uint32_t seq_ = 0;
  portMUX_TYPE mux_ = portMUX_INITIALIZER_UNLOCKED;
};
