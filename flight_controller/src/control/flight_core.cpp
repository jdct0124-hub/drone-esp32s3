#include "flight_core.h"

#include <math.h>

#include "../config.h"
#include "mixer.h"

static const float kRadToDeg = 57.2957795f;
static const float kDegToRad = 0.0174532925f;
static const float kSampleHz = (float)LOOP_HZ;

static const ArmConfig kArmCfg = {ARM_MAX_THROTTLE, ARM_MAX_TILT_DEG, FAILSAFE_LAND_MS, FAILSAFE_MAX_MS};
static const float kHomeTrack = 0.02f;  // desarmado: el "suelo" sigue al barometro (~1 s a 50 Hz)

static float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

void FlightCore::init(const float accel_g[3], uint32_t now_ms) {
  mahony_init(&ahrs_, MAHONY_KP_BOOT, MAHONY_KI);
  mahony_init_from_accel(&ahrs_, accel_g[0], accel_g[1], accel_g[2]);
  for (int i = 0; i < 3; i++) {
    biquad_lpf_init(&gyro_lpf_[i], GYRO_LPF_HZ, kSampleHz, 0.7071f);
    biquad_notch_init(&gyro_notch_[i], GYRO_NOTCH_HZ, kSampleHz, GYRO_NOTCH_Q);
    pid_init(&pid_[i], DTERM_LPF_HZ, kSampleHz);
  }
  for (int i = 0; i < 4; i++) pt1_init(&rc_smooth_[i], RC_SMOOTH_HZ, 1.0f / kSampleHz);
  arm_ = arming_initial();
  boot_ms_ = now_ms;
  resetControllers();
}

void FlightCore::resetControllers() {
  for (int i = 0; i < 3; i++) {
    pid_reset(&pid_[i]);
    pid_out_[i] = 0.0f;
  }
  airmode_active_ = false;
  saturated_ = false;
  alt_hold_reset(&alt_hold_);
  alt_active_ = false;
}

// Altura: el acelerometro vertical en cada lazo, el barometro cuando llega.
// Desarmado, el cero de altura sigue al barometro (deriva del clima).
void FlightCore::updateAltitude(const FlightInputs &in, float dt) {
  if (in.baro_new) {
    if (!baro_seen_) {
      home_alt_ = in.baro_alt_m;
      alt_est_reset(&alt_est_, 0.0f);
      baro_seen_ = true;
    }
    if (arm_.state == FlightState::DISARMED) home_alt_ += (in.baro_alt_m - home_alt_) * kHomeTrack;
    alt_est_baro(&alt_est_, in.baro_alt_m - home_alt_);
  }
  baro_ok_ = BARO_ENABLED && baro_seen_ && in.baro_ok;
  if (!baro_seen_) return;
  const float az_up = alt_vertical_accel(in.accel_g, ahrs_.q0, ahrs_.q1, ahrs_.q2, ahrs_.q3);
  alt_est_update(&alt_est_, az_up, dt, alt_cfg_.est_tau_s);
}

// Throttle del modo altura. En failsafe baja a velocidad fija hasta aterrizar.
float FlightCore::altitudeThrottle(const RcInput &rc, bool failsafe, float dt, uint32_t now_ms) {
  const float tilt_cos = cosf(att_.tilt_deg * kDegToRad);
  if (!alt_active_) {
    // Si ya vuela, sostiene la altura actual sin salto de throttle.
    const bool airborne = airmode_active_ && throttle_ > THROTTLE_LOW;
    alt_hold_engage(&alt_hold_, alt_cfg_, alt_est_, airborne, throttle_, tilt_cos);
    alt_active_ = true;
  }
  const float climb = failsafe ? -FAILSAFE_DESCENT_MPS : alt_stick_to_climb(rc.throttle, alt_cfg_);
  const AltState before = alt_hold_.state;
  const float thr = alt_hold_step(&alt_hold_, alt_cfg_, alt_est_, climb, tilt_cos, dt, now_ms);
  if (before == AltState::FLYING && alt_hold_.state == AltState::LANDED) {
    airmode_active_ = false;  // en el suelo otra vez: sin PID ni integrador
  }
  return thr;
}

void FlightCore::computeSetpoints(const RcInput &rc, bool failsafe) {
  const float roll = rc_deadband(rc.roll, STICK_DEADBAND);
  const float pitch = rc_deadband(rc.pitch, STICK_DEADBAND);
  const float yaw = rc_deadband(rc.yaw, STICK_DEADBAND);

  // En failsafe se fuerza el modo angulo con sticks centrados: el dron se
  // nivela y baja con FAILSAFE_THROTTLE.
  if (failsafe || rc.angle_mode) {
    const float roll_sp = failsafe ? 0.0f : roll * ANGLE_MAX_DEG;
    const float pitch_sp = failsafe ? 0.0f : pitch * ANGLE_MAX_DEG;
    rate_sp_[0] = clampf(angle_kp_ * (roll_sp - att_.roll_deg), -ANGLE_MAX_RATE_DPS, ANGLE_MAX_RATE_DPS);
    rate_sp_[1] = clampf(angle_kp_ * (pitch_sp - att_.pitch_deg), -ANGLE_MAX_RATE_DPS, ANGLE_MAX_RATE_DPS);
  } else {
    rate_sp_[0] = rc_rate_curve(roll, RATE_ROLL_DPS, RATE_EXPO_RP);
    rate_sp_[1] = rc_rate_curve(pitch, RATE_PITCH_DPS, RATE_EXPO_RP);
  }
  rate_sp_[2] = failsafe ? 0.0f : rc_rate_curve(yaw, RATE_YAW_DPS, RATE_EXPO_YAW);
}

FlightOutputs FlightCore::step(const FlightInputs &in) {
  FlightOutputs out = {{0, 0, 0, 0}, false};
  const float dt = clampf(in.dt, 0.0002f, 0.005f);

  // 1. Gyro: notch (si esta activo) y pasa-bajos.
  for (int i = 0; i < 3; i++) {
    gyro_f_[i] = biquad_apply(&gyro_lpf_[i], biquad_apply(&gyro_notch_[i], in.gyro_dps[i]));
  }

  // 2. Actitud.
  ahrs_.kp = (uint32_t)(in.now_ms - boot_ms_) < MAHONY_BOOT_MS ? MAHONY_KP_BOOT : MAHONY_KP;
  mahony_update(&ahrs_, gyro_f_[0] * kDegToRad, gyro_f_[1] * kDegToRad, gyro_f_[2] * kDegToRad,
                in.accel_g[0], in.accel_g[1], in.accel_g[2], dt);
  float r, p, y;
  mahony_euler(&ahrs_, &r, &p, &y);
  att_ = {r * kRadToDeg, p * kRadToDeg, y * kRadToDeg, mahony_tilt(&ahrs_) * kRadToDeg};
  updateAltitude(in, dt);

  // 3. Mando suavizado (llega a 100 Hz, el lazo va a 1 kHz).
  RcInput rc = in.rc;
  rc.throttle = pt1_apply(&rc_smooth_[0], in.rc.throttle);
  rc.roll = pt1_apply(&rc_smooth_[1], in.rc.roll);
  rc.pitch = pt1_apply(&rc_smooth_[2], in.rc.pitch);
  rc.yaw = pt1_apply(&rc_smooth_[3], in.rc.yaw);

  // 4. Armado / failsafe (con el throttle crudo: armar exige el stick abajo de verdad).
  // En modo altura el stick vuelve al centro: basta con que no pida subir.
  const bool alt_req = in.rc.alt_hold;
  const float arm_thr = (alt_req && baro_ok_ && in.rc.throttle <= 0.5f + alt_cfg_.deadband)
                            ? 0.0f : in.rc.throttle;
  const FlightState before = arm_.state;
  const ArmInputs ai = {in.now_ms,    in.link_ok,    in.rc.arm,      arm_thr,
                        true,         in.imu_fault,  att_.tilt_deg,  in.battery_ok,
                        in.bench_mode, alt_req && !baro_ok_, baro_ok_,
                        alt_active_ && alt_hold_.state == AltState::LANDED};
  arm_ = arming_step(arm_, ai, kArmCfg);

  if (arm_.state == FlightState::DISARMED) {
    resetControllers();
    throttle_ = 0.0f;
    return out;
  }
  if (before == FlightState::DISARMED) {
    resetControllers();
    // Altura 0 = donde se armo.
    home_alt_ += alt_est_.h;
    alt_est_.baro_h -= alt_est_.h;
    alt_est_.h = 0.0f;
  }

  // 5. Consignas y throttle. El modo altura implica modo angulo.
  const bool failsafe = arm_.state == FlightState::FAILSAFE;
  const bool use_alt = baro_ok_ && (failsafe || alt_req);
  if (use_alt) rc.angle_mode = true;
  computeSetpoints(rc, failsafe);
  if (use_alt) {
    throttle_ = altitudeThrottle(rc, failsafe, dt, in.now_ms);
  } else {
    alt_active_ = false;
    throttle_ = failsafe ? FAILSAFE_THROTTLE : rc.throttle;
  }
  if (throttle_ > AIRMODE_ACTIVATE_THR) airmode_active_ = true;
  const bool on_ground = !airmode_active_ && throttle_ < THROTTLE_LOW;

  // 6. PID de velocidad angular. En tierra no se integra ni se corrige:
  // si no, el I acumula el error de estar apoyado y el dron vuelca al despegar.
  float cmd[3] = {0, 0, 0};
  if (on_ground) {
    for (int i = 0; i < 3; i++) pid_reset(&pid_[i]);
  } else {
    const float tpa = tpa_factor(throttle_, TPA_BREAKPOINT, TPA_RATE);
    const bool integrate = !saturated_;  // anti-windup: no integrar si los motores ya no dan mas
    for (int i = 0; i < 3; i++) {
      cmd[i] = pid_update(&gains_[i], &pid_[i], rate_sp_[i], gyro_f_[i], dt, tpa, integrate);
    }
  }

  for (int i = 0; i < 3; i++) pid_out_[i] = cmd[i];

  // 7. Mezcla.
  const MixerOutput mix = mixer_quadx(throttle_, cmd[0], cmd[1], cmd[2], MOTOR_IDLE, airmode_active_);
  saturated_ = mix.saturated;
  for (int i = 0; i < 4; i++) out.motor[i] = mix.motor[i];
  out.motors_on = true;
  return out;
}
