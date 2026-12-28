// Pruebas del barometro (MS5611), el estimador de altura y el modo
// "mantener altura" en lazo cerrado con el FlightCore completo.
#include <string.h>

#include "../../flight_controller/src/config.h"
#include "../../flight_controller/src/control/altitude.h"
#include "../../flight_controller/src/control/flight_core.h"
#include "../../flight_controller/src/drivers/ms5611_math.h"
#include "check.h"

static void test_ms5611() {
  printf("barometro MS5611\n");
  // Ejemplo numerico del datasheet MS5611-01BA03.
  uint16_t prom[8] = {0, 40127, 36924, 23317, 23282, 33464, 28312, 0};
  BaroSample s;
  ms5611_compute(prom, 9085466, 8569150, &s);
  CHECK(s.temp_centi == 2007);
  CHECK(s.pressure_pa == 100009);

  prom[7] = (uint16_t)((prom[7] & 0xFFF0) | ms5611_crc4(prom));
  CHECK(ms5611_prom_ok(prom));
  prom[3] ^= 0x0100;  // bit alterado en el bus
  CHECK(!ms5611_prom_ok(prom));
  uint16_t empty[8];
  memset(empty, 0xFF, sizeof(empty));
  CHECK(!ms5611_prom_ok(empty));  // sin chip: el bus lee 0xFFFF

  // Por debajo de 20 C entra la compensacion de 2.o orden: sigue siendo continua.
  prom[3] ^= 0x0100;
  BaroSample warm, cold;
  ms5611_compute(prom, 9085466, 8569150 - 30000, &cold);
  ms5611_compute(prom, 9085466, 8569150 + 30000, &warm);
  CHECK(cold.temp_centi < 2000 && warm.temp_centi > 2000);
  CHECK(cold.pressure_pa > 99000 && cold.pressure_pa < 101000 && warm.pressure_pa > 99000 && warm.pressure_pa < 101000);
}

static const AltConfig kCfg = {ALT_EST_TAU_S, ALT_STICK_DEADBAND, ALT_MAX_CLIMB_MPS, ALT_MAX_DESCENT_MPS,
                               ALT_KP,        ALT_VEL_KP,         ALT_VEL_KI,        ALT_I_LIMIT,
                               ALT_HOVER_THROTTLE, ALT_LAND_DETECT_MS};

static void test_alt_basics() {
  printf("altura: stick, presion, acelerometro\n");
  NEAR(alt_stick_to_climb(0.5f, kCfg), 0.0f, 1e-6);
  NEAR(alt_stick_to_climb(0.5f + ALT_STICK_DEADBAND * 0.9f, kCfg), 0.0f, 1e-6);
  NEAR(alt_stick_to_climb(1.0f, kCfg), ALT_MAX_CLIMB_MPS, 1e-5);
  NEAR(alt_stick_to_climb(0.0f, kCfg), -ALT_MAX_DESCENT_MPS, 1e-5);
  CHECK(alt_stick_to_climb(0.7f, kCfg) > 0.0f && alt_stick_to_climb(0.7f, kCfg) < ALT_MAX_CLIMB_MPS);

  NEAR(alt_from_pressure(101325.0f), 0.0f, 0.01f);
  NEAR(alt_from_pressure(89875.0f), 1000.0f, 5.0f);

  const float rest[3] = {0, 0, -1};
  NEAR(alt_vertical_accel(rest, 1, 0, 0, 0), 0.0f, 1e-4);
  const float push[3] = {0, 0, -1.5f};  // empuje de 1.5 g hacia arriba
  NEAR(alt_vertical_accel(push, 1, 0, 0, 0), 0.5f * 9.80665f, 1e-3);
}

static void test_alt_estimator() {
  printf("estimador de altura\n");
  AltEstimator e;
  alt_est_reset(&e, 0.0f);
  // Sube a 1 m/s con el acelerometro sesgado +0.3 m/s^2 y baro ruidoso a 50 Hz.
  uint32_t lcg = 1;
  float h = 0;
  for (int i = 0; i < 8000; i++) {
    const float t = i * 0.001f;
    const float v = t < 2 ? 0.5f * t : 1.0f;
    const float a = t < 2 ? 0.5f : 0.0f;
    h += v * 0.001f;
    alt_est_update(&e, a + 0.3f, 0.001f, ALT_EST_TAU_S);
    if (i % 20 == 0) {
      lcg = lcg * 1664525u + 1013904223u;
      alt_est_baro(&e, h + ((int)((lcg >> 8) % 1000) - 500) * 0.0003f);  // +-15 cm
    }
  }
  NEAR(e.h, h, 0.25f);
  NEAR(e.vz, 1.0f, 0.15f);
  NEAR(e.acc_bias, -0.3f, 0.1f);  // aprendio el sesgo
}

// ------------------------------------------------ vuelo vertical en lazo cerrado
struct VSim {
  float h = 0, v = 0, thrust = 0;
  bool grounded = true;
  float max_impact = 0;
  uint32_t lcg = 7;

  void step(const FlightOutputs &out, float dt) {
    float target = 0;
    for (int i = 0; i < 4; i++) {
      const float m = out.motors_on ? out.motor[i] : 0.0f;
      target += 11.0f * m * m;  // mismo motor que el simulador: 11 N a fondo
    }
    thrust += (target - thrust) * dt / 0.03f;
    v += (thrust / 0.6f - 9.80665f) * dt;
    h += v * dt;
    grounded = h <= 0.0f;
    if (grounded) {
      if (-v > max_impact) max_impact = -v;
      h = 0;
      if (v < 0) v = 0;
    }
  }
  // Acelerometro (FRD, g): en el suelo la reaccion completa el peso.
  float accel_z() const {
    const float sf_up = (grounded && thrust < 0.6f * 9.80665f) ? 9.80665f : thrust / 0.6f;
    return -sf_up / 9.80665f;
  }
  float baro() {
    lcg = lcg * 1664525u + 1013904223u;
    return 1500.0f + h + ((int)((lcg >> 8) % 1000) - 500) * 0.0002f;  // +-10 cm
  }
};

struct AltRun {
  FlightCore fc;
  VSim sim;
  uint32_t t = 0;
  RcInput rc = {0.5f, 0, 0, 0, false, true, true};
  bool link = true;
  bool baro = true;

  AltRun() {
    const float acc[3] = {0, 0, -1};
    fc.init(acc, 0);
  }
  void run(int ms) {
    for (int i = 0; i < ms; i++, t++) {
      FlightInputs in = {};
      in.now_ms = t;
      in.dt = 0.001f;
      in.accel_g[2] = sim.accel_z();
      in.rc = rc;
      in.link_ok = link;
      in.battery_ok = true;
      in.baro_new = baro && t % 20 == 0;
      in.baro_alt_m = in.baro_new ? sim.baro() : 0.0f;
      in.baro_ok = baro;
      sim.step(fc.step(in), 0.001f);
    }
  }
};

static void test_alt_hold_flight() {
  printf("mantener altura en lazo cerrado\n");
  AltRun r;
  r.run(2600);
  // Stick en el centro (resorte): igual se puede armar en modo altura.
  r.rc.arm = true;
  r.run(200);
  CHECK(r.fc.state() == FlightState::ARMED);
  CHECK(r.fc.altHold().state == AltState::LANDED);
  CHECK(r.sim.grounded);

  r.rc.throttle = 0.9f;  // subir
  r.run(2500);
  printf("  despegue: %.2f m\n", r.sim.h);
  CHECK(r.sim.h > 2.0f);

  r.rc.throttle = 0.5f;  // soltar: se queda quieto
  r.run(1500);
  const float h0 = r.sim.h;
  r.run(4000);
  printf("  soltando el stick: %.2f m -> %.2f m (v %.2f m/s)\n", h0, r.sim.h, r.sim.v);
  NEAR(r.sim.h, h0, 0.3f);
  NEAR(r.sim.v, 0.0f, 0.2f);
  NEAR(r.fc.altitude().h, r.sim.h, 0.3f);

  r.rc.throttle = 0.1f;  // bajar hasta el suelo
  r.run(8000);
  printf("  aterrizaje: altura %.2f m, impacto %.2f m/s, estado %d\n", r.sim.h, r.sim.max_impact,
         (int)r.fc.altHold().state);
  CHECK(r.sim.grounded);
  CHECK(r.fc.altHold().state == AltState::LANDED);
  CHECK(r.sim.max_impact < 1.6f);
  CHECK(r.fc.state() == FlightState::ARMED);  // aterrizado pero armado (motores en idle)
}

static void test_alt_failsafe() {
  printf("failsafe con barometro\n");
  AltRun r;
  r.run(2600);
  r.rc.arm = true;
  r.run(100);
  r.rc.throttle = 1.0f;
  r.run(4000);
  r.rc.throttle = 0.5f;
  r.run(1000);
  const float h0 = r.sim.h;
  r.link = false;  // se pierde el mando a varios metros
  r.run(1000);
  CHECK(r.fc.state() == FlightState::FAILSAFE);
  r.run(20000);
  printf("  desde %.1f m: estado %d, altura %.2f m, impacto %.2f m/s\n", h0, (int)r.fc.state(), r.sim.h,
         r.sim.max_impact);
  CHECK(h0 > 5.0f);  // mas alto de lo que el failsafe viejo alcanzaba a bajar en 5 s
  CHECK(r.fc.state() == FlightState::DISARMED);
  CHECK(r.sim.grounded);
  CHECK(r.sim.max_impact < 1.6f);  // bajo, no cayo
}

static void test_alt_needs_baro() {
  printf("modo altura sin barometro\n");
  AltRun r;
  r.baro = false;
  r.run(2600);
  r.rc.arm = true;
  r.run(50);
  CHECK(r.fc.state() == FlightState::DISARMED);
  CHECK(r.fc.armBlock() == ArmBlock::NO_BARO);
}

void run_alt_tests() {
  test_ms5611();
  test_alt_basics();
  test_alt_estimator();
  test_alt_hold_flight();
  test_alt_failsafe();
  test_alt_needs_baro();
}
