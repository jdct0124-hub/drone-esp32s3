// Pruebas en el PC de la logica portable (sin ESP32).
// Ejecutar: tests/host/run_tests.sh
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "../../flight_controller/src/common/protocol.h"
#include "../../flight_controller/src/config.h"
#include "../../flight_controller/src/control/arming.h"
#include "../../flight_controller/src/control/dshot_frame.h"
#include "../../flight_controller/src/control/filters.h"
#include "../../flight_controller/src/control/flight_core.h"
#include "../../flight_controller/src/control/mahony.h"
#include "../../flight_controller/src/control/mixer.h"
#include "../../flight_controller/src/control/pid.h"
#include "../../transmitter/src/sticks.h"

#include "check.h"

static const float D2R = 0.0174532925f, R2D = 57.2957795f;

// ---------------------------------------------------------------- protocolo
static void test_protocol() {
  printf("protocolo\n");
  const uint8_t ref[] = "123456789";
  CHECK(link_crc16(ref, 9) == 0x29B1);  // valor de referencia CRC-16/CCITT-FALSE

  RcPacket p = {};
  p.type = PKT_RC;
  p.ver = LINK_PROTO_VER;
  p.net_id = LINK_NET_ID;
  p.throttle = 500;
  p.roll = -250;
  link_seal(&p, sizeof(p));
  CHECK(link_valid(&p, sizeof(p), sizeof(RcPacket), PKT_RC));
  CHECK(!link_valid(&p, sizeof(p) - 1, sizeof(RcPacket), PKT_RC));
  CHECK(!link_valid(&p, sizeof(p), sizeof(RcPacket), PKT_TELEM));

  RcPacket bad = p;
  bad.roll = 250;  // bit alterado en el aire
  CHECK(!link_valid(&bad, sizeof(bad), sizeof(RcPacket), PKT_RC));

  RcPacket other = p;
  other.net_id = 0x12345678;
  link_seal(&other, sizeof(other));
  CHECK(!link_valid(&other, sizeof(other), sizeof(RcPacket), PKT_RC));

  CHECK(sizeof(RcPacket) == 19);
  CHECK(sizeof(TelemPacket) == 25);
}

// ---------------------------------------------------------------- DShot
static void test_dshot() {
  printf("dshot\n");
  CHECK(dshot_frame(1046, false) == 0x82C6);  // ejemplo clasico de la especificacion
  CHECK((dshot_frame(0, false) & 0xFFF0) == 0);
  CHECK((dshot_frame(48, true) & 0x10) == 0x10);  // bit de telemetria
  CHECK(dshot_throttle(0.0f) == 48);
  CHECK(dshot_throttle(-1.0f) == 48);
  CHECK(dshot_throttle(1.0f) == 2047);
  CHECK(dshot_throttle(0.5f) == 1048);
}

// ---------------------------------------------------------------- filtros
static float sine_gain(Biquad f, float hz, float fs) {
  float peak = 0;
  for (int i = 0; i < 4000; i++) {
    const float y = biquad_apply(&f, sinf(2.0f * 3.14159265f * hz * i / fs));
    if (i > 2000) peak = fmaxf(peak, fabsf(y));
  }
  return peak;
}

static void test_filters() {
  printf("filtros\n");
  Biquad lpf;
  biquad_lpf_init(&lpf, 90.0f, 1000.0f, 0.7071f);
  NEAR(sine_gain(lpf, 5.0f, 1000.0f), 1.0f, 0.02f);
  NEAR(sine_gain(lpf, 90.0f, 1000.0f), 0.707f, 0.05f);
  CHECK(sine_gain(lpf, 300.0f, 1000.0f) < 0.12f);

  Biquad notch;
  biquad_notch_init(&notch, 200.0f, 1000.0f, 2.0f);
  CHECK(sine_gain(notch, 200.0f, 1000.0f) < 0.05f);
  NEAR(sine_gain(notch, 20.0f, 1000.0f), 1.0f, 0.03f);

  Biquad off;
  biquad_notch_init(&off, 0.0f, 1000.0f, 2.0f);
  CHECK(biquad_apply(&off, 3.5f) == 3.5f);

  // reset en regimen: sin transitorio
  biquad_lpf_init(&lpf, 90.0f, 1000.0f, 0.7071f);
  biquad_reset(&lpf, 10.0f);
  NEAR(biquad_apply(&lpf, 10.0f), 10.0f, 1e-3f);

  Pt1 pt;
  pt1_init(&pt, 10.0f, 0.001f);
  for (int i = 0; i < 1000; i++) pt1_apply(&pt, 1.0f);
  NEAR(pt.y, 1.0f, 1e-3f);
}

// ---------------------------------------------------------------- Mahony
// Lectura del acelerometro (FRD, en g) en reposo con roll/pitch dados.
static void accel_at(float roll, float pitch, float a[3]) {
  // abajo en ejes del cuerpo = (-sin p, sin r cos p, cos r cos p); acc = -abajo
  a[0] = sinf(pitch);
  a[1] = -sinf(roll) * cosf(pitch);
  a[2] = -cosf(roll) * cosf(pitch);
}

static void test_mahony() {
  printf("mahony\n");
  Mahony m;
  float a[3], r, p, y;

  accel_at(20 * D2R, -10 * D2R, a);
  mahony_init(&m, 0.5f, 0.0f);
  mahony_init_from_accel(&m, a[0], a[1], a[2]);
  mahony_euler(&m, &r, &p, &y);
  NEAR(r * R2D, 20.0f, 0.01f);
  NEAR(p * R2D, -10.0f, 0.01f);

  // Converge desde nivelado hacia lo que dice el acelerometro.
  accel_at(20 * D2R, 0, a);
  mahony_init(&m, 2.0f, 0.0f);
  for (int i = 0; i < 5000; i++) mahony_update(&m, 0, 0, 0, a[0], a[1], a[2], 0.001f);
  mahony_euler(&m, &r, &p, &y);
  NEAR(r * R2D, 20.0f, 0.5f);
  NEAR(p * R2D, 0.0f, 0.5f);

  accel_at(0, 15 * D2R, a);
  mahony_init(&m, 2.0f, 0.0f);
  for (int i = 0; i < 5000; i++) mahony_update(&m, 0, 0, 0, a[0], a[1], a[2], 0.001f);
  mahony_euler(&m, &r, &p, &y);
  NEAR(p * R2D, 15.0f, 0.5f);
  NEAR(mahony_tilt(&m) * R2D, 15.0f, 0.5f);

  // Solo gyro (kp = 0): 45 grados/s durante 1 s en cada eje.
  mahony_init(&m, 0.0f, 0.0f);
  for (int i = 0; i < 1000; i++) mahony_update(&m, 45 * D2R, 0, 0, 0, 0, -1, 0.001f);
  mahony_euler(&m, &r, &p, &y);
  NEAR(r * R2D, 45.0f, 0.1f);

  mahony_init(&m, 0.0f, 0.0f);
  for (int i = 0; i < 1000; i++) mahony_update(&m, 0, 0, 45 * D2R, 0, 0, -1, 0.001f);
  mahony_euler(&m, &r, &p, &y);
  NEAR(y * R2D, 45.0f, 0.1f);

  // Con aceleracion fuerte (3 g) no corrige: no se deja enganar en maniobras.
  mahony_init(&m, 2.0f, 0.0f);
  for (int i = 0; i < 1000; i++) mahony_update(&m, 0, 0, 0, 0, -3.0f, 0, 0.001f);
  mahony_euler(&m, &r, &p, &y);
  NEAR(r * R2D, 0.0f, 0.01f);
}

// ---------------------------------------------------------------- mezclador
static void test_mixer() {
  printf("mezclador\n");
  MixerOutput o = mixer_quadx(0.5f, 0.1f, 0, 0, 0.0f, false);  // roll +
  CHECK(o.motor[2] > o.motor[0] && o.motor[3] > o.motor[1]);   // izquierdos suben
  o = mixer_quadx(0.5f, 0, 0.1f, 0, 0.0f, false);              // pitch + (nariz arriba)
  CHECK(o.motor[1] > o.motor[0] && o.motor[3] > o.motor[2]);   // delanteros suben
  o = mixer_quadx(0.5f, 0, 0, 0.1f, 0.0f, false);              // yaw + (nariz derecha)
  CHECK(o.motor[1] > o.motor[0] && o.motor[2] > o.motor[3]);   // los CCW suben
  CHECK(!o.saturated);

  // Idle: con el dron armado ningun motor baja del minimo.
  o = mixer_quadx(0.0f, 0, 0, 0, 0.05f, false);
  for (int i = 0; i < 4; i++) NEAR(o.motor[i], 0.05f, 1e-6f);

  // Correccion enorme: se escala, se marca saturado, todo en 0..1.
  o = mixer_quadx(0.5f, 2.0f, 1.0f, 0, 0.0f, true);
  CHECK(o.saturated);
  for (int i = 0; i < 4; i++) CHECK(o.motor[i] >= 0.0f && o.motor[i] <= 1.0f);
  CHECK(o.motor[3] > o.motor[0]);  // se conserva el sentido de la correccion

  // Airmode: con throttle 0 aun hay diferencia entre motores.
  o = mixer_quadx(0.0f, 0.2f, 0, 0, 0.0f, true);
  CHECK(o.motor[2] - o.motor[0] > 0.3f);
  o = mixer_quadx(0.0f, 0.2f, 0, 0, 0.0f, false);
  CHECK(o.motor[2] - o.motor[0] < 0.25f);

  NEAR(rc_rate_curve(1.0f, 600, 0.3f), 600.0f, 1e-3f);
  NEAR(rc_rate_curve(-1.0f, 600, 0.3f), -600.0f, 1e-3f);
  CHECK(rc_rate_curve(0.5f, 600, 0.3f) < 300.0f);  // expo suaviza el centro
  CHECK(rc_deadband(0.01f, 0.02f) == 0.0f);
  NEAR(rc_deadband(1.0f, 0.02f), 1.0f, 1e-6f);
  NEAR(tpa_factor(0.3f, 0.5f, 0.3f), 1.0f, 1e-6f);
  NEAR(tpa_factor(1.0f, 0.5f, 0.3f), 0.7f, 1e-6f);
}

// ---------------------------------------------------------------- PID
static void test_pid() {
  printf("pid\n");
  const PidGains g = {0.001f, 0.01f, 0.0f, 0.0f, 0.05f, 0.5f};
  PidState s;
  pid_init(&s, 70.0f, 1000.0f);
  NEAR(pid_update(&g, &s, 100.0f, 0.0f, 0.001f, 1.0f, false), 0.1f, 1e-5f);

  // El integrador respeta su limite (anti-windup).
  for (int i = 0; i < 100000; i++) pid_update(&g, &s, 100.0f, 0.0f, 0.001f, 1.0f, true);
  NEAR(s.integ, 0.05f, 1e-6f);
  // Congelado no crece ni decrece.
  const float before = s.integ;
  pid_update(&g, &s, -100.0f, 0.0f, 0.001f, 1.0f, false);
  CHECK(s.integ == before);
  // Salida limitada.
  CHECK(pid_update(&g, &s, 10000.0f, 0.0f, 0.001f, 1.0f, true) <= 0.5f);

  // D sobre la medida: un salto de consigna no produce pico de D.
  const PidGains gd = {0.0f, 0.0f, 0.001f, 0.0f, 0.0f, 1.0f};
  pid_init(&s, 0.0f, 1000.0f);
  pid_update(&gd, &s, 0.0f, 0.0f, 0.001f, 1.0f, false);
  NEAR(pid_update(&gd, &s, 500.0f, 0.0f, 0.001f, 1.0f, false), 0.0f, 1e-6f);
}

// ---------------------------------------------------------------- armado
static ArmInputs ok_inputs(uint32_t t) {
  return ArmInputs{t, true, false, 0.0f, true, false, 2.0f, true, false, false, false, false};
}

static void test_arming() {
  printf("armado\n");
  const ArmConfig cfg = {0.05f, 25.0f, 5000, 0};
  ArmStatus s = arming_initial();
  ArmInputs in = ok_inputs(0);

  // Encendido con el interruptor en ON: no arma hasta bajarlo y subirlo.
  in.arm_switch = true;
  s = arming_step(s, in, cfg);
  CHECK(s.state == FlightState::DISARMED);
  in.arm_switch = false;
  s = arming_step(s, in, cfg);
  in.arm_switch = true;
  s = arming_step(s, in, cfg);
  CHECK(s.state == FlightState::ARMED);

  // Desarma al bajar el interruptor.
  in.arm_switch = false;
  s = arming_step(s, in, cfg);
  CHECK(s.state == FlightState::DISARMED);

  // Throttle alto bloquea el armado.
  in.throttle = 0.3f;
  in.arm_switch = true;
  s = arming_step(s, in, cfg);
  CHECK(s.state == FlightState::DISARMED);
  CHECK(s.block == ArmBlock::THROTTLE_HIGH);
  // Bajar el throttle con el interruptor ya en ON no arma (hace falta flanco).
  in.throttle = 0.0f;
  s = arming_step(s, in, cfg);
  CHECK(s.state == FlightState::DISARMED);

  // Inclinado, sin bateria, sin enlace, prueba de motores: bloquean.
  ArmInputs t = ok_inputs(0);
  t.tilt_deg = 40;
  CHECK(arming_step(arming_initial(), t, cfg).block == ArmBlock::TILTED);
  t = ok_inputs(0);
  t.battery_ok = false;
  CHECK(arming_step(arming_initial(), t, cfg).block == ArmBlock::BATTERY_LOW);
  t = ok_inputs(0);
  t.link_ok = false;
  CHECK(arming_step(arming_initial(), t, cfg).block == ArmBlock::NO_LINK);
  t = ok_inputs(0);
  t.bench_mode = true;
  CHECK(arming_step(arming_initial(), t, cfg).block == ArmBlock::BENCH_MODE);

  // Failsafe: se pierde el enlace armado -> FAILSAFE -> recupera -> ARMED.
  s = arming_initial();
  in = ok_inputs(1000);
  s = arming_step(s, in, cfg);
  in.arm_switch = true;
  s = arming_step(s, in, cfg);
  CHECK(s.state == FlightState::ARMED);
  in.link_ok = false;
  in.now_ms = 2000;
  s = arming_step(s, in, cfg);
  CHECK(s.state == FlightState::FAILSAFE);
  in.link_ok = true;
  in.now_ms = 2500;
  s = arming_step(s, in, cfg);
  CHECK(s.state == FlightState::ARMED);

  // Failsafe largo: corta motores y no se rearma solo al volver el enlace.
  in.link_ok = false;
  in.now_ms = 3000;
  s = arming_step(s, in, cfg);
  in.now_ms = 3000 + 5000;
  s = arming_step(s, in, cfg);
  CHECK(s.state == FlightState::DISARMED);
  in.link_ok = true;
  in.now_ms = 9000;
  s = arming_step(s, in, cfg);
  CHECK(s.state == FlightState::DISARMED);

  // Falla del IMU: desarma aunque todo lo demas este bien.
  s.state = FlightState::ARMED;
  in.imu_fault = true;
  s = arming_step(s, in, cfg);
  CHECK(s.state == FlightState::DISARMED);
  CHECK(s.block == ArmBlock::IMU_FAULT);
}

// ---------------------------------------------------------------- transmisor
static void test_sticks() {
  printf("sticks del transmisor\n");
  CHECK(tx_map_throttle(150, 150, 3950, false) == 0);
  CHECK(tx_map_throttle(3950, 150, 3950, false) == 1000);
  CHECK(tx_map_throttle(0, 150, 3950, false) == 0);
  CHECK(tx_map_throttle(4095, 150, 3950, false) == 1000);
  CHECK(tx_map_throttle(150, 150, 3950, true) == 1000);
  CHECK(tx_map_stick(2048, 2048, 1900, false) == 0);
  CHECK(tx_map_stick(2048 + 1900, 2048, 1900, false) == 500);
  CHECK(tx_map_stick(0, 2048, 1900, false) == -500);
  CHECK(tx_map_stick(2048 + 950, 2048, 1900, true) == -250);
}

// ---------------------------------------------------------------- simulacion
// Cuerpo rigido de un 5" (solo rotacion) con motores de primer orden, para
// verificar signos, estabilidad y seguimiento del lazo completo.
struct Sim {
  float q[4] = {1, 0, 0, 0};     // cuerpo -> tierra
  float w[3] = {0, 0, 0};        // rad/s, FRD
  float thrust[4] = {0, 0, 0, 0};
};

static void sim_step(Sim &s, const float motor_cmd[4], float dt) {
  const float kMaxThrust = 12.0f, kTau = 0.025f, kArm = 0.08f, kYaw = 0.012f;
  const float I[3] = {0.0025f, 0.0025f, 0.0045f};
  for (int i = 0; i < 4; i++) s.thrust[i] += (motor_cmd[i] * kMaxThrust - s.thrust[i]) * dt / kTau;
  const float *T = s.thrust;
  const float tau[3] = {kArm * (T[2] + T[3] - T[0] - T[1]),
                        kArm * (T[1] + T[3] - T[0] - T[2]),
                        kYaw * (T[1] + T[2] - T[0] - T[3])};
  for (int i = 0; i < 3; i++) s.w[i] += tau[i] / I[i] * dt;
  float *q = s.q;
  const float gx = s.w[0], gy = s.w[1], gz = s.w[2], h = 0.5f * dt;
  const float q0 = q[0], q1 = q[1], q2 = q[2], q3 = q[3];
  q[0] = q0 + h * (-q1 * gx - q2 * gy - q3 * gz);
  q[1] = q1 + h * (q0 * gx + q2 * gz - q3 * gy);
  q[2] = q2 + h * (q0 * gy - q1 * gz + q3 * gx);
  q[3] = q3 + h * (q0 * gz + q1 * gy - q2 * gx);
  const float n = sqrtf(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
  for (int i = 0; i < 4; i++) q[i] /= n;
}

static void sim_sense(const Sim &s, FlightInputs &in) {
  const float *q = s.q;
  // Simplificacion: el acelerometro ve la gravedad (vuelo casi estatico).
  const float down[3] = {2 * (q[1] * q[3] - q[0] * q[2]), 2 * (q[0] * q[1] + q[2] * q[3]),
                         q[0] * q[0] - q[1] * q[1] - q[2] * q[2] + q[3] * q[3]};
  for (int i = 0; i < 3; i++) {
    in.gyro_dps[i] = s.w[i] * R2D;
    in.accel_g[i] = -down[i];
  }
}

static float sim_roll_deg(const Sim &s) {
  const float *q = s.q;
  return atan2f(2 * (q[0] * q[1] + q[2] * q[3]), 1 - 2 * (q[1] * q[1] + q[2] * q[2])) * R2D;
}
static float sim_pitch_deg(const Sim &s) {
  const float *q = s.q;
  return asinf(2 * (q[0] * q[2] - q[3] * q[1])) * R2D;
}

struct Run {
  Sim sim;
  FlightCore fc;
  uint32_t t_ms = 0;
  RcInput rc = {0, 0, 0, 0, false, true, false};

  Run() {
    const float acc[3] = {0, 0, -1};
    fc.init(acc, 0);
  }
  // Avanza 'ms' milisegundos a 1 kHz. Devuelve el |w| maximo (grados/s).
  float run(int ms) {
    float wmax = 0;
    for (int i = 0; i < ms; i++) {
      FlightInputs in = {};
      in.now_ms = t_ms;
      in.dt = 0.001f;
      in.rc = rc;
      in.link_ok = true;
      in.battery_ok = true;
      sim_sense(sim, in);
      const FlightOutputs out = fc.step(in);
      const float stop[4] = {0, 0, 0, 0};
      sim_step(sim, out.motors_on ? out.motor : stop, 0.001f);
      t_ms++;
      for (int k = 0; k < 3; k++) wmax = fmaxf(wmax, fabsf(sim.w[k] * R2D));
    }
    return wmax;
  }
  void arm() {
    run(2500);  // pasa el arranque rapido del estimador
    rc.arm = true;
    run(10);
  }
};

static void test_closed_loop() {
  printf("simulacion en lazo cerrado\n");

  // Modo angulo: pedir 20 grados de roll y luego volver a nivel.
  {
    Run r;
    r.arm();
    CHECK(r.fc.state() == FlightState::ARMED);
    r.rc.throttle = 0.5f;
    r.run(500);
    r.rc.roll = 20.0f / ANGLE_MAX_DEG;
    r.run(1500);
    printf("  angulo: roll pedido 20.0, obtenido %.1f\n", sim_roll_deg(r.sim));
    NEAR(sim_roll_deg(r.sim), 20.0f, 2.0f);
    NEAR(sim_pitch_deg(r.sim), 0.0f, 2.0f);
    r.rc.roll = 0.0f;
    r.rc.pitch = -15.0f / ANGLE_MAX_DEG;
    r.run(1500);
    printf("  angulo: pitch pedido -15.0, obtenido %.1f\n", sim_pitch_deg(r.sim));
    NEAR(sim_pitch_deg(r.sim), -15.0f, 2.0f);
    NEAR(sim_roll_deg(r.sim), 0.0f, 2.0f);
    // Quieto al final: sin oscilacion sostenida.
    r.rc.pitch = 0.0f;
    r.run(1500);
    const float wmax = r.run(500);
    printf("  angulo: velocidad residual maxima %.2f dps\n", wmax);
    CHECK(wmax < 5.0f);
  }

  // Acro: seguir una consigna de velocidad de roll.
  {
    Run r;
    r.rc.angle_mode = false;
    r.arm();
    r.rc.throttle = 0.5f;
    r.run(300);
    r.rc.roll = 0.5f;
    const float target = rc_rate_curve(rc_deadband(0.5f, STICK_DEADBAND), RATE_ROLL_DPS, RATE_EXPO_RP);
    r.run(400);
    printf("  acro: velocidad pedida %.0f dps, obtenida %.0f dps\n", target, r.sim.w[0] * R2D);
    NEAR(r.sim.w[0] * R2D, target, 0.1f * target);
  }

  // Perturbacion: un golpe de 300 dps en pitch se corrige en modo angulo.
  {
    Run r;
    r.arm();
    r.rc.throttle = 0.5f;
    r.run(500);
    r.sim.w[1] = 300 * D2R;
    r.run(1500);
    printf("  perturbacion: pitch final %.2f grados\n", sim_pitch_deg(r.sim));
    NEAR(sim_pitch_deg(r.sim), 0.0f, 1.5f);
  }

  // Failsafe: sin enlace se nivela solo y luego corta motores.
  {
    Run r;
    r.arm();
    r.rc.throttle = 0.5f;
    r.rc.roll = 0.5f;
    r.run(1000);
    // Se corta el enlace durante 6 s.
    bool leveled = false;
    for (int i = 0; i < 6000; i++) {
      FlightInputs in = {};
      in.now_ms = r.t_ms++;
      in.dt = 0.001f;
      in.rc = r.rc;
      in.link_ok = false;
      in.battery_ok = true;
      sim_sense(r.sim, in);
      const FlightOutputs out = r.fc.step(in);
      const float stop[4] = {0, 0, 0, 0};
      sim_step(r.sim, out.motors_on ? out.motor : stop, 0.001f);
      if (i == 2000) leveled = fabsf(sim_roll_deg(r.sim)) < 2.0f;
    }
    CHECK(leveled);
    CHECK(r.fc.state() == FlightState::DISARMED);
  }

  // En tierra (throttle bajo, sin airmode) no hay correccion: el I no acumula.
  {
    Run r;
    r.arm();
    r.rc.throttle = 0.0f;
    r.sim.w[0] = 50 * D2R;
    FlightInputs in = {};
    in.now_ms = r.t_ms;
    in.dt = 0.001f;
    in.rc = r.rc;
    in.link_ok = true;
    in.battery_ok = true;
    sim_sense(r.sim, in);
    const FlightOutputs out = r.fc.step(in);
    for (int i = 0; i < 4; i++) NEAR(out.motor[i], MOTOR_IDLE, 1e-6f);
  }
}

int main() {
  test_protocol();
  test_dshot();
  test_filters();
  test_mahony();
  test_mixer();
  test_pid();
  test_arming();
  test_sticks();
  test_closed_loop();
  run_hil_tests();
  run_alt_tests();
  printf("\n%d comprobaciones, %d fallos -> %s\n", g_checks, g_fail, g_fail ? "FALLO" : "OK");
  return g_fail ? 1 : 0;
}
