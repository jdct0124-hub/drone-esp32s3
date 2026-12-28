#include "altitude.h"

#include <math.h>

static const float kG = 9.80665f;
static const float kMinTiltCos = 0.7071f;  // no compensa mas alla de 45 grados

static float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

void alt_est_reset(AltEstimator *e, float h) {
  e->h = h;
  e->vz = 0.0f;
  e->acc_bias = 0.0f;
  e->baro_h = h;
}

void alt_est_update(AltEstimator *e, float az_up, float dt, float tau_s) {
  const float k1 = 3.0f / tau_s, k2 = 3.0f / (tau_s * tau_s), k3 = 1.0f / (tau_s * tau_s * tau_s);
  const float err = e->baro_h - e->h;  // contra la ultima lectura del barometro
  e->acc_bias += err * k3 * dt;
  e->vz += (az_up + e->acc_bias) * dt + err * k2 * dt;
  e->h += e->vz * dt + err * k1 * dt;
}

void alt_est_baro(AltEstimator *e, float h_baro) { e->baro_h = h_baro; }

float alt_vertical_accel(const float a[3], float q0, float q1, float q2, float q3) {
  // Fila z de la matriz cuerpo -> NED.
  const float r20 = 2.0f * (q1 * q3 - q0 * q2);
  const float r21 = 2.0f * (q2 * q3 + q0 * q1);
  const float r22 = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3;
  const float sf_down = (r20 * a[0] + r21 * a[1] + r22 * a[2]) * kG;  // fuerza especifica, abajo
  return -(sf_down + kG);                                              // aceleracion, arriba
}

float alt_from_pressure(float p) { return 44330.0f * (1.0f - powf(p / 101325.0f, 0.190295f)); }

float alt_stick_to_climb(float stick, const AltConfig &cfg) {
  const float s = clampf(stick, 0.0f, 1.0f) - 0.5f;
  if (fabsf(s) <= cfg.deadband) return 0.0f;
  const float span = 0.5f - cfg.deadband;
  const float k = (fabsf(s) - cfg.deadband) / span;  // 0..1
  return s > 0 ? k * cfg.max_climb_mps : -k * cfg.max_descent_mps;
}

void alt_hold_reset(AltHold *s) {
  *s = {};
  s->state = AltState::LANDED;
}

void alt_hold_engage(AltHold *s, const AltConfig &cfg, const AltEstimator &e, bool airborne,
                     float current_throttle, float tilt_cos) {
  alt_hold_reset(s);
  if (!airborne) return;
  s->state = AltState::FLYING;
  s->target_h = e.h;
  s->holding = true;
  // Sin salto: el I arranca donde estaba el throttle manual.
  const float level_thr = current_throttle * fmaxf(tilt_cos, kMinTiltCos);
  s->integ = clampf(level_thr - cfg.hover_throttle, -cfg.i_limit, cfg.i_limit);
  s->throttle = current_throttle;
}

float alt_hold_step(AltHold *s, const AltConfig &cfg, const AltEstimator &e, float climb_sp,
                    float tilt_cos, float dt, uint32_t now_ms) {
  if (s->state == AltState::LANDED) {
    s->throttle = 0.0f;
    s->vz_sp = 0.0f;
    if (climb_sp <= 0.0f) return 0.0f;
    // Despegue: arranca desde el hover y sube con el stick.
    s->state = AltState::FLYING;
    s->integ = 0.0f;
    s->holding = false;
    s->landing_timing = false;
  }

  if (climb_sp != 0.0f) {
    s->holding = false;
    s->vz_sp = climb_sp;
  } else {
    if (!s->holding) {  // se solto el stick: se congela la altura de ese momento
      s->holding = true;
      s->target_h = e.h + e.vz * 0.3f;  // un poco adelante: frena sin rebotar
    }
    s->vz_sp = clampf(cfg.kp * (s->target_h - e.h), -cfg.max_descent_mps, cfg.max_climb_mps);
  }

  const float err = s->vz_sp - e.vz;
  const float base = cfg.hover_throttle + cfg.vel_kp * err;
  const float unclamped = base + s->integ;
  // Anti-windup: no integrar si el throttle ya esta en un tope y el error empuja hacia alli.
  const bool sat_hi = unclamped >= 0.95f && err > 0;
  const bool sat_lo = unclamped <= 0.0f && err < 0;
  if (!sat_hi && !sat_lo) s->integ = clampf(s->integ + cfg.vel_ki * err * dt, -cfg.i_limit, cfg.i_limit);
  s->throttle = clampf((base + s->integ) / fmaxf(tilt_cos, kMinTiltCos), 0.0f, 0.95f);

  // Aterrizaje: se pide bajar, pero ya no baja y el throttle quedo por debajo
  // del necesario para volar (el suelo sostiene el dron).
  const bool looks_landed = s->vz_sp < 0.0f && fabsf(e.vz) < 0.25f &&
                            s->throttle < cfg.hover_throttle * 0.85f;
  if (looks_landed) {
    if (!s->landing_timing) {
      s->landing_timing = true;
      s->landing_since_ms = now_ms;
    } else if ((uint32_t)(now_ms - s->landing_since_ms) >= cfg.land_detect_ms) {
      alt_hold_reset(s);
      return 0.0f;
    }
  } else {
    s->landing_timing = false;
  }
  return s->throttle;
}
