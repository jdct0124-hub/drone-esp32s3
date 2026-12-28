// Nucleo del controlador de vuelo: de (IMU + mando) a (4 motores).
// Portable, sin Arduino: el mismo codigo corre en el ESP32 y en la
// simulacion de tests/host.
#pragma once
#include <stdint.h>

#include "../config.h"
#include "altitude.h"
#include "arming.h"
#include "filters.h"
#include "mahony.h"
#include "pid.h"

struct RcInput {
  float throttle;  // 0..1
  float roll, pitch, yaw;  // -1..1
  bool arm;
  bool angle_mode;
  bool alt_hold;   // mantener altura: throttle 0.5 = quieto
};

struct FlightInputs {
  uint32_t now_ms;
  float dt;              // s desde la muestra anterior
  float gyro_dps[3];     // FRD, ya sin sesgo
  float accel_g[3];
  RcInput rc;
  bool link_ok;
  bool imu_fault;
  bool battery_ok;
  bool bench_mode;
  bool baro_new;     // llego una muestra nueva del barometro en este lazo
  float baro_alt_m;  // altura barometrica (atmosfera estandar)
  bool baro_ok;      // el barometro sigue entregando muestras
};

struct FlightOutputs {
  float motor[4];        // 0..1 con el dron armado
  bool motors_on;        // false -> enviar "parado" (DShot 0) a los ESC
};

struct Attitude {
  float roll_deg, pitch_deg, yaw_deg, tilt_deg;
};

class FlightCore {
 public:
  // accel_g: lectura en reposo para arrancar el estimador ya nivelado.
  void init(const float accel_g[3], uint32_t now_ms);
  FlightOutputs step(const FlightInputs &in);

  FlightState state() const { return arm_.state; }
  ArmBlock armBlock() const { return arm_.block; }
  Attitude attitude() const { return att_; }
  const float *rateSetpoint() const { return rate_sp_; }
  const float *gyroFiltered() const { return gyro_f_; }
  const float *pidOutput() const { return pid_out_; }

  // Ajuste en marcha (consola "pid"). Arrancan con los valores de config.h.
  // axis: 0 roll, 1 pitch, 2 yaw.
  const PidGains &gains(int axis) const { return gains_[axis]; }
  void setGains(int axis, const PidGains &g) { gains_[axis] = g; }
  float angleKp() const { return angle_kp_; }
  void setAngleKp(float kp) { angle_kp_ = kp; }
  const AltConfig &altConfig() const { return alt_cfg_; }
  void setAltGains(float kp, float vel_kp, float vel_ki) {
    alt_cfg_.kp = kp;
    alt_cfg_.vel_kp = vel_kp;
    alt_cfg_.vel_ki = vel_ki;
  }

  // Altura (m sobre el punto de armado) y estado del modo altura.
  const AltEstimator &altitude() const { return alt_est_; }
  const AltHold &altHold() const { return alt_hold_; }
  bool altActive() const { return alt_active_; }
  bool baroOk() const { return baro_ok_; }
  float throttleOut() const { return throttle_; }

 private:
  void resetControllers();
  void computeSetpoints(const RcInput &rc, bool failsafe);
  void updateAltitude(const FlightInputs &in, float dt);
  float altitudeThrottle(const RcInput &rc, bool failsafe, float dt, uint32_t now_ms);

  Mahony ahrs_{};
  Biquad gyro_lpf_[3]{};
  Biquad gyro_notch_[3]{};
  Pt1 rc_smooth_[4]{};  // throttle, roll, pitch, yaw
  PidState pid_[3]{};
  ArmStatus arm_{};
  Attitude att_{};
  float gyro_f_[3] = {0, 0, 0};
  float rate_sp_[3] = {0, 0, 0};
  float pid_out_[3] = {0, 0, 0};
  PidGains gains_[3] = {PID_ROLL, PID_PITCH, PID_YAW};
  float angle_kp_ = ANGLE_KP;
  AltConfig alt_cfg_ = {ALT_EST_TAU_S,    ALT_STICK_DEADBAND, ALT_MAX_CLIMB_MPS, ALT_MAX_DESCENT_MPS,
                        ALT_KP,           ALT_VEL_KP,         ALT_VEL_KI,        ALT_I_LIMIT,
                        ALT_HOVER_THROTTLE, ALT_LAND_DETECT_MS};
  AltEstimator alt_est_{};
  AltHold alt_hold_{};
  bool alt_active_ = false;
  bool baro_seen_ = false;
  bool baro_ok_ = false;
  float home_alt_ = 0.0f;
  float throttle_ = 0.0f;
  bool airmode_active_ = false;
  bool saturated_ = false;
  uint32_t boot_ms_ = 0;
};
