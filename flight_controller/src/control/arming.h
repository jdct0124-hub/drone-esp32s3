// Maquina de estados de armado y failsafe. Portable y sin efectos: recibe
// el estado anterior y devuelve el nuevo, asi se prueba en el PC.
#pragma once
#include <stdint.h>

enum class FlightState : uint8_t { DISARMED = 0, ARMED = 1, FAILSAFE = 2 };

// Motivo por el que no se puede armar (se envia por telemetria).
enum class ArmBlock : uint8_t {
  NONE = 0,
  NO_LINK,
  THROTTLE_HIGH,
  TILTED,
  IMU_NOT_READY,
  BATTERY_LOW,
  BENCH_MODE,     // prueba de motores por consola en curso
  IMU_FAULT,      // el IMU dejo de entregar datos
  NO_BARO,        // se pidio mantener altura y el barometro no responde
};

struct ArmConfig {
  float max_arm_throttle;     // 0..1
  float max_arm_tilt_deg;
  uint32_t failsafe_land_ms;  // sin barometro: tiempo en failsafe antes de cortar motores
  uint32_t failsafe_max_ms;   // con barometro: tope por si nunca detecta el aterrizaje (0 = sin tope)
};

struct ArmInputs {
  uint32_t now_ms;
  bool link_ok;
  bool arm_switch;
  float throttle;
  bool imu_ready;
  bool imu_fault;
  float tilt_deg;
  bool battery_ok;
  bool bench_mode;
  bool baro_missing;  // modo altura pedido sin barometro
  bool alt_ok;        // el failsafe puede bajar con el barometro (hasta aterrizar)
  bool landed;        // el modo altura detecto el aterrizaje
};

struct ArmStatus {
  FlightState state;
  ArmBlock block;
  bool prev_switch;
  uint32_t failsafe_since_ms;
};

// Estado inicial: prev_switch = true obliga a ver el interruptor en OFF
// antes de armar (si se enciende con el interruptor en ON no arranca).
ArmStatus arming_initial();
ArmStatus arming_step(const ArmStatus &prev, const ArmInputs &in, const ArmConfig &cfg);
