#include "battery.h"

void Battery::begin(int pin, float divider, float cal, int cells) {
  pin_ = pin;
  scale_ = divider * cal / 1000.0f;  // mV en el pin -> V del pack
  cells_ = cells > 0 ? cells : 1;
  analogSetPinAttenuation(pin_, ADC_11db);  // rango hasta ~3.1 V en el pin
  pt1_init(&filt_, 1.0f, 0.02f);            // 1 Hz: ignora las caidas por carga
  primed_ = false;
}

float Battery::update() { return updateFromPinMv((float)analogReadMilliVolts(pin_)); }

float Battery::updateFromPinMv(float pin_mv) {
  const float v = pin_mv * scale_;
  if (!primed_) {
    filt_.y = v;
    primed_ = true;
  }
  return pt1_apply(&filt_, v);
}
