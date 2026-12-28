#include "pid.h"

static float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

void pid_init(PidState *s, float dterm_lpf_hz, float sample_hz) {
  biquad_lpf_init(&s->dterm_lpf, dterm_lpf_hz, sample_hz, 0.7071f);
  pid_reset(s);
}

void pid_reset(PidState *s) {
  s->integ = 0.0f;
  s->prev_meas = 0.0f;
  s->has_prev = false;
  biquad_reset(&s->dterm_lpf, 0.0f);
}

float pid_update(const PidGains *g, PidState *s, float setpoint, float meas,
                 float dt, float p_d_scale, bool integrate) {
  const float err = setpoint - meas;

  // D sobre la medida (no sobre el error): un cambio brusco del mando no
  // produce un pico de D ("derivative kick").
  float d_meas = 0.0f;
  if (s->has_prev && dt > 0.0f) {
    d_meas = (meas - s->prev_meas) / dt;
  }
  s->prev_meas = meas;
  s->has_prev = true;
  const float d_filtered = biquad_apply(&s->dterm_lpf, d_meas);

  if (integrate) {
    s->integ = clampf(s->integ + g->ki * err * dt, -g->i_limit, g->i_limit);
  }

  const float p = g->kp * err * p_d_scale;
  const float d = -g->kd * d_filtered * p_d_scale;
  const float ff = g->kff * setpoint;
  return clampf(p + s->integ + d + ff, -g->out_limit, g->out_limit);
}
