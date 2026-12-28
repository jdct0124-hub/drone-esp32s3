#include "filters.h"

#include <math.h>

static const float kPi = 3.14159265f;

void pt1_init(Pt1 *f, float cutoff_hz, float dt_s) {
  if (cutoff_hz <= 0.0f) {
    f->k = 1.0f;
  } else {
    const float rc = 1.0f / (2.0f * kPi * cutoff_hz);
    f->k = dt_s / (rc + dt_s);
  }
  f->y = 0.0f;
}

float pt1_apply(Pt1 *f, float x) {
  f->y += f->k * (x - f->y);
  return f->y;
}

static void biquad_passthrough(Biquad *f) {
  f->b0 = 1.0f;
  f->b1 = f->b2 = f->a1 = f->a2 = 0.0f;
  f->s1 = f->s2 = 0.0f;
}

// Un biquad por encima de ~0.45*fs pierde sentido (Nyquist): se desactiva.
static bool biquad_freq_ok(float hz, float sample_hz) {
  return hz > 0.0f && hz < 0.45f * sample_hz;
}

void biquad_lpf_init(Biquad *f, float cutoff_hz, float sample_hz, float q) {
  if (!biquad_freq_ok(cutoff_hz, sample_hz)) {
    biquad_passthrough(f);
    return;
  }
  const float w0 = 2.0f * kPi * cutoff_hz / sample_hz;
  const float cs = cosf(w0);
  const float alpha = sinf(w0) / (2.0f * q);
  const float a0 = 1.0f + alpha;
  f->b0 = ((1.0f - cs) * 0.5f) / a0;
  f->b1 = (1.0f - cs) / a0;
  f->b2 = f->b0;
  f->a1 = (-2.0f * cs) / a0;
  f->a2 = (1.0f - alpha) / a0;
  f->s1 = f->s2 = 0.0f;
}

void biquad_notch_init(Biquad *f, float center_hz, float sample_hz, float q) {
  if (!biquad_freq_ok(center_hz, sample_hz)) {
    biquad_passthrough(f);
    return;
  }
  const float w0 = 2.0f * kPi * center_hz / sample_hz;
  const float cs = cosf(w0);
  const float alpha = sinf(w0) / (2.0f * q);
  const float a0 = 1.0f + alpha;
  f->b0 = 1.0f / a0;
  f->b1 = (-2.0f * cs) / a0;
  f->b2 = f->b0;
  f->a1 = f->b1;
  f->a2 = (1.0f - alpha) / a0;
  f->s1 = f->s2 = 0.0f;
}

float biquad_apply(Biquad *f, float x) {
  const float y = f->b0 * x + f->s1;
  f->s1 = f->b1 * x - f->a1 * y + f->s2;
  f->s2 = f->b2 * x - f->a2 * y;
  return y;
}

// Deja el filtro en regimen estacionario en 'value' (evita el transitorio
// al arrancar con la lectura del gyro distinta de cero).
void biquad_reset(Biquad *f, float value) {
  const float dc_gain = (f->b0 + f->b1 + f->b2) / (1.0f + f->a1 + f->a2);
  const float y = value * dc_gain;
  f->s1 = y - f->b0 * value;
  f->s2 = f->b2 * value - f->a2 * y;
}
