#include "arming.h"

ArmStatus arming_initial() {
  ArmStatus s;
  s.state = FlightState::DISARMED;
  s.block = ArmBlock::NONE;
  s.prev_switch = true;
  s.failsafe_since_ms = 0;
  return s;
}

static ArmBlock arm_block_for(const ArmInputs &in, const ArmConfig &cfg) {
  if (in.imu_fault) return ArmBlock::IMU_FAULT;
  if (!in.imu_ready) return ArmBlock::IMU_NOT_READY;
  if (in.bench_mode) return ArmBlock::BENCH_MODE;
  if (!in.link_ok) return ArmBlock::NO_LINK;
  if (!in.battery_ok) return ArmBlock::BATTERY_LOW;
  if (in.baro_missing) return ArmBlock::NO_BARO;
  if (in.throttle > cfg.max_arm_throttle) return ArmBlock::THROTTLE_HIGH;
  if (in.tilt_deg > cfg.max_arm_tilt_deg) return ArmBlock::TILTED;
  return ArmBlock::NONE;
}

ArmStatus arming_step(const ArmStatus &prev, const ArmInputs &in, const ArmConfig &cfg) {
  ArmStatus next = prev;
  const bool rising_edge = in.arm_switch && !prev.prev_switch;
  next.prev_switch = in.arm_switch;
  next.block = arm_block_for(in, cfg);

  // Un fallo del IMU corta los motores en cualquier estado: sin actitud no
  // hay control posible.
  if (in.imu_fault) {
    next.state = FlightState::DISARMED;
    return next;
  }

  switch (prev.state) {
    case FlightState::DISARMED:
      if (rising_edge && next.block == ArmBlock::NONE) {
        next.state = FlightState::ARMED;
      }
      break;

    case FlightState::ARMED:
      if (!in.link_ok) {
        next.state = FlightState::FAILSAFE;
        next.failsafe_since_ms = in.now_ms;
      } else if (!in.arm_switch) {
        next.state = FlightState::DISARMED;
      }
      break;

    case FlightState::FAILSAFE: {
      const uint32_t elapsed = in.now_ms - prev.failsafe_since_ms;
      // Con barometro baja hasta tocar el suelo; sin el, corta a tiempo fijo.
      const bool timed_out = in.alt_ok ? (cfg.failsafe_max_ms && elapsed >= cfg.failsafe_max_ms)
                                       : elapsed >= cfg.failsafe_land_ms;
      if (in.landed || timed_out) {
        next.state = FlightState::DISARMED;
      } else if (in.link_ok) {
        // Enlace recuperado: se obedece al interruptor de nuevo.
        next.state = in.arm_switch ? FlightState::ARMED : FlightState::DISARMED;
      }
      break;
    }
  }
  return next;
}
