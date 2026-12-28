// Medicion del voltaje de la bateria por divisor resistivo en el ADC1.
#pragma once
#include <Arduino.h>

#include "../control/filters.h"

class Battery {
 public:
  void begin(int pin, float divider, float cal, int cells);
  // Llamar a ~50 Hz. Devuelve el voltaje filtrado del pack.
  float update();
  // Igual que update() pero con la lectura del pin ya hecha (modo HIL: el
  // simulador manda los milivoltios que habria en el pin del divisor).
  float updateFromPinMv(float pin_mv);
  float volts() const { return filt_.y; }
  float cellVolts() const { return filt_.y / cells_; }
  bool present() const { return filt_.y > 2.0f * cells_; }  // > 2 V/celda

 private:
  int pin_ = -1;
  float scale_ = 1.0f;
  int cells_ = 1;
  Pt1 filt_{};
  bool primed_ = false;
};
