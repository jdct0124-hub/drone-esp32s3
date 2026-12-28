// Filtros digitales para el lazo de control. Codigo portable (sin Arduino):
// se prueba en el PC con tests/host.
#pragma once

// Pasa-bajos de primer orden (suavizado de mandos, bateria).
struct Pt1 {
  float k;
  float y;
};

void pt1_init(Pt1 *f, float cutoff_hz, float dt_s);
float pt1_apply(Pt1 *f, float x);

// Biquad (RBJ cookbook), forma directa II transpuesta.
struct Biquad {
  float b0, b1, b2, a1, a2;
  float s1, s2;
};

// cutoff_hz <= 0 deja el filtro como paso directo (desactivado).
void biquad_lpf_init(Biquad *f, float cutoff_hz, float sample_hz, float q);
void biquad_notch_init(Biquad *f, float center_hz, float sample_hz, float q);
float biquad_apply(Biquad *f, float x);
void biquad_reset(Biquad *f, float value);
