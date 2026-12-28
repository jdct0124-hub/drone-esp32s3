// Tarea de vuelo: nucleo 1, prioridad alta, despertada por el data-ready
// del IMU (1 kHz). Lee IMU -> FlightCore -> DShot.
#pragma once
#include <Arduino.h>

#include "../control/flight_core.h"
#include "../control/tuning.h"
#include "../drivers/battery.h"
#include "../link/rc_link.h"

struct FlightSnapshot {
  FlightState state;
  ArmBlock block;
  Attitude att;
  float gyro_dps[3];
  float motor[4];
  float imu_temp_c;
  float alt_m;       // altura estimada sobre el punto de armado
  bool baro_ok;
  bool alt_active;   // el modo altura esta controlando el throttle
  uint16_t loop_us_max;
  uint32_t imu_errors;
  uint32_t dshot_dropped;
  uint32_t stack_free_bytes;
  bool imu_ready;
  bool imu_fault;
};

// Devuelve false si el IMU no responde (el dron no podra armar).
bool flight_start(RcLink *link, Battery *battery);

// Copia coherente del estado para consola y telemetria.
// reset_loop_max reinicia el maximo de tiempo de lazo.
FlightSnapshot flight_snapshot(bool reset_loop_max);

// Prueba de motores SIN HELICES: solo con el dron desarmado.
// motor 0 = todos, 1..4 = uno. fraction se limita a MOTOR_TEST_MAX.
bool flight_bench_motor(int motor, float fraction, uint32_t duration_ms);
void flight_bench_stop();

// Ajuste de PID en marcha (comando "pid"). Se aplica en el siguiente lazo.
bool flight_tune(const TuneCmd &cmd);
TuneState flight_gains();
