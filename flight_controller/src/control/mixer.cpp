#include "mixer.h"

#include <math.h>

// {roll, pitch, yaw} por motor, convencion FRD de mahony.h:
// roll+ sube los motores izquierdos, pitch+ los delanteros,
// yaw+ (nariz a la derecha) los que giran CCW.
static const float kMix[4][3] = {
    {-1.0f, -1.0f, -1.0f},  // M1 trasero derecho, CW
    {-1.0f, +1.0f, +1.0f},  // M2 delantero derecho, CCW
    {+1.0f, -1.0f, +1.0f},  // M3 trasero izquierdo, CCW
    {+1.0f, +1.0f, -1.0f},  // M4 delantero izquierdo, CW
};

static float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

MixerOutput mixer_quadx(float throttle, float roll, float pitch, float yaw,
                        float idle, bool airmode) {
  MixerOutput out = {{0, 0, 0, 0}, false};
  float mix[4];
  float mn = 1e9f, mx = -1e9f;
  for (int i = 0; i < 4; i++) {
    mix[i] = kMix[i][0] * roll + kMix[i][1] * pitch + kMix[i][2] * yaw;
    mn = fminf(mn, mix[i]);
    mx = fmaxf(mx, mix[i]);
  }

  // Si la correccion pedida no cabe en el rango de los motores, se escala
  // entera: se conserva la proporcion entre ejes (el dron no se tuerce).
  const float range = mx - mn;
  if (range > 1.0f) {
    const float k = 1.0f / range;
    for (int i = 0; i < 4; i++) mix[i] *= k;
    mn *= k;
    mx *= k;
    out.saturated = true;
  }

  float thr = clampf(throttle, 0.0f, 1.0f);
  if (airmode) {
    thr = clampf(thr, -mn, 1.0f - mx);
  }

  for (int i = 0; i < 4; i++) {
    const float raw = thr + mix[i];
    if (raw < 0.0f || raw > 1.0f) out.saturated = true;
    out.motor[i] = idle + (1.0f - idle) * clampf(raw, 0.0f, 1.0f);
  }
  return out;
}

float rc_rate_curve(float stick, float max_dps, float expo) {
  const float s = clampf(stick, -1.0f, 1.0f);
  const float e = clampf(expo, 0.0f, 1.0f);
  return max_dps * (e * s * s * s + (1.0f - e) * s);
}

float rc_deadband(float stick, float band) {
  const float a = fabsf(stick);
  if (a <= band) return 0.0f;
  const float scaled = (a - band) / (1.0f - band);
  return copysignf(clampf(scaled, 0.0f, 1.0f), stick);
}

float tpa_factor(float throttle, float breakpoint, float tpa_rate) {
  if (throttle <= breakpoint || breakpoint >= 1.0f) return 1.0f;
  const float t = (throttle - breakpoint) / (1.0f - breakpoint);
  return 1.0f - tpa_rate * clampf(t, 0.0f, 1.0f);
}
