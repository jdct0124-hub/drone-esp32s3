// PID del lazo interno (velocidad angular) y P del lazo externo (angulo).
#pragma once

#include "filters.h"

struct PidGains {
  float kp;         // salida por (grado/s) de error
  float ki;
  float kd;
  float kff;        // feedforward: salida por (grado/s) de consigna
  float i_limit;    // |termino I| maximo (unidades de salida del mezclador)
  float out_limit;  // |salida| maxima
};

struct PidState {
  float integ;
  float prev_meas;
  bool has_prev;
  Biquad dterm_lpf;
};

void pid_init(PidState *s, float dterm_lpf_hz, float sample_hz);
void pid_reset(PidState *s);

// setpoint y meas en grados/s. p_d_scale atenua P y D (TPA).
// integrate = false congela el integrador (anti-windup por saturacion o en tierra).
float pid_update(const PidGains *g, PidState *s, float setpoint, float meas,
                 float dt, float p_d_scale, bool integrate);
