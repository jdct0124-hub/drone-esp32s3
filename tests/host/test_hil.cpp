// Pruebas del modo HIL: decodificacion del IMU, tramas del puerto serie,
// comando "pid" y ganancias en marcha.
#include <string.h>

#include "../../flight_controller/src/common/hil_protocol.h"
#include "../../flight_controller/src/control/flight_core.h"
#include "../../flight_controller/src/control/tuning.h"
#include "../../flight_controller/src/drivers/icm42688_decode.h"
#include "check.h"

static void put_be16(uint8_t *p, int16_t v) {
  p[0] = (uint8_t)((uint16_t)v >> 8);
  p[1] = (uint8_t)((uint16_t)v & 0xFF);
}

static void test_icm_decode() {
  printf("decodificacion del IMU\n");
  // Chip plano, cara arriba: el acelerometro ve +1 g en su eje z.
  uint8_t b[kIcmBurstLen] = {};
  put_be16(&b[0], 1325);   // ~35 C
  put_be16(&b[6], 4096);   // accel z = +1 g
  put_be16(&b[8], 164);    // gyro x = +10 dps
  put_be16(&b[10], -328);  // gyro y = -20 dps
  ImuSample s;
  CHECK(icm42688_decode(b, &s));
  // Ejes por defecto: cuerpo = {x, -y, -z} del chip (FRD).
  NEAR(s.accel_g[2], -1.0f, 1e-4);
  NEAR(s.gyro_dps[0], 10.0f, 1e-3);
  NEAR(s.gyro_dps[1], 20.0f, 1e-3);
  NEAR(s.gyro_dps[2], 0.0f, 1e-3);
  NEAR(s.temp_c, 35.0f, 0.01f);

  put_be16(&b[8], -32768);
  put_be16(&b[10], -32768);
  CHECK(!icm42688_decode(b, &s));  // dato no valido del chip
}

static void test_hil_frames() {
  printf("tramas HIL\n");
  CHECK(sizeof(HilImu) == 22);
  CHECK(sizeof(HilRc) == 9);
  CHECK(sizeof(HilMotor) == 10);
  CHECK(sizeof(HilDebug) == 88);
  CHECK(sizeof(HilBaro) == 24);

  HilMotor m = {1234, {1, 2, 3, 0xFFFF}};
  uint8_t stream[128];
  size_t n = 0;
  const char text[] = "hola\n";
  memcpy(stream, text, 5);
  n = 5;
  n += hil_frame(HIL_MOTOR, &m, sizeof(m), &stream[n]);
  const size_t second = n;
  n += hil_frame(HIL_MOTOR, &m, sizeof(m), &stream[n]);

  HilParser p;
  hil_parser_init(&p);
  int text_bytes = 0, frames = 0;
  for (size_t i = 0; i < n; i++) {
    const HilParse r = hil_parse_byte(&p, stream[i]);
    if (r == HIL_PARSE_TEXT) text_bytes++;
    if (r == HIL_PARSE_FRAME) {
      frames++;
      CHECK(hil_type(&p) == HIL_MOTOR);
      CHECK(hil_len(&p) == sizeof(HilMotor));
      HilMotor got;
      memcpy(&got, hil_payload(&p), sizeof(got));
      CHECK(got.seq == 1234 && got.dshot[3] == 0xFFFF);
    }
  }
  CHECK(text_bytes == 5);
  CHECK(frames == 2);

  // Un byte alterado descarta la trama; la siguiente se recupera.
  stream[second - 3] ^= 0x10;
  hil_parser_init(&p);
  frames = 0;
  for (size_t i = 0; i < n; i++) frames += hil_parse_byte(&p, stream[i]) == HIL_PARSE_FRAME;
  CHECK(frames == 1);
  CHECK(p.crc_errors == 1);

  // Largo imposible: no se queda esperando 200 bytes.
  hil_parser_init(&p);
  const uint8_t junk[] = {HIL_SYNC0, HIL_SYNC1, HIL_IMU, 200};
  for (uint8_t c : junk) hil_parse_byte(&p, c);
  CHECK(p.state == 0);
}

static void test_tuning() {
  printf("comando pid\n");
  TuneCmd c;
  char err[96];
  CHECK(tune_parse(nullptr, &c, err, sizeof(err)) && c.kind == TuneKind::SHOW);
  CHECK(tune_parse("", &c, err, sizeof(err)) && c.kind == TuneKind::SHOW);

  CHECK(tune_parse("roll 0.002 0.02 0.00002", &c, err, sizeof(err)));
  CHECK(c.kind == TuneKind::SET_AXIS && c.axis == 0 && !c.has_kff);
  NEAR(c.kp, 0.002f, 1e-9);
  CHECK(tune_parse("yaw 0.001 0.01 0 0.0005", &c, err, sizeof(err)));
  CHECK(c.axis == 2 && c.has_kff);
  NEAR(c.kff, 0.0005f, 1e-9);
  CHECK(tune_parse("angle 6", &c, err, sizeof(err)) && c.kind == TuneKind::SET_ANGLE);

  CHECK(!tune_parse("roll 1 0.01 0", &c, err, sizeof(err)));      // kp absurdo
  CHECK(!tune_parse("roll -0.001 0.01 0", &c, err, sizeof(err)));  // negativo
  CHECK(!tune_parse("roll 0.001 abc 0", &c, err, sizeof(err)));
  CHECK(!tune_parse("roll 0.001 0.01", &c, err, sizeof(err)));     // falta kd
  CHECK(!tune_parse("alas 0.001 0.01 0", &c, err, sizeof(err)));
  CHECK(!tune_parse("angle 50", &c, err, sizeof(err)));
  CHECK(strlen(err) > 0);

  TuneState st = {{PID_ROLL, PID_PITCH, PID_YAW}, ANGLE_KP, {ALT_KP, ALT_VEL_KP, ALT_VEL_KI}};
  const float i_lim = st.axis[1].i_limit;
  tune_parse("pitch 0.003 0.03 0.00003", &c, err, sizeof(err));
  tune_apply(c, &st);
  NEAR(st.axis[1].kp, 0.003f, 1e-9);
  NEAR(st.axis[1].i_limit, i_lim, 1e-9);  // los limites no se tocan
  tune_parse("angle 7.5", &c, err, sizeof(err));
  tune_apply(c, &st);
  NEAR(st.angle_kp, 7.5f, 1e-6);
  CHECK(tune_parse("alt 1.5 0.2 0.15", &c, err, sizeof(err)) && c.kind == TuneKind::SET_ALT);
  tune_apply(c, &st);
  NEAR(st.alt.vel_kp, 0.2f, 1e-6);
  CHECK(!tune_parse("alt 1.5 0.2", &c, err, sizeof(err)));
  CHECK(!tune_parse("alt 9 0.2 0.1", &c, err, sizeof(err)));

  char out[256];
  tune_format(st, out, sizeof(out));
  CHECK(strstr(out, "pid pitch 0.003 0.03 3e-05 0\n") != nullptr);
  CHECK(strstr(out, "pid angle 7.5\n") != nullptr);
  CHECK(strstr(out, "pid alt 1.5 0.2 0.15\n") != nullptr);
}

// Lleva un FlightCore a armado y en el aire, en el modo pedido.
static void arm_core(FlightCore &fc, bool angle_mode) {
  const float acc[3] = {0, 0, -1};
  fc.init(acc, 0);
  FlightInputs in = {};
  in.dt = 0.001f;
  in.accel_g[2] = -1.0f;
  in.link_ok = true;
  in.battery_ok = true;
  in.rc.angle_mode = angle_mode;
  for (uint32_t t = 0; t < 2600; t++) {
    in.now_ms = t;
    in.rc.arm = t > 2500;
    in.rc.throttle = t > 2550 ? 0.5f : 0.0f;
    fc.step(in);
  }
}

static FlightInputs airborne_inputs(bool angle_mode) {
  FlightInputs in = {};
  in.now_ms = 2600;
  in.dt = 0.001f;
  in.accel_g[2] = -1.0f;
  in.link_ok = true;
  in.battery_ok = true;
  in.rc = {0.5f, 0.0f, 0.0f, 0.0f, true, angle_mode, false};
  return in;
}

static void test_live_gains() {
  printf("ganancias en marcha\n");
  FlightCore a, b;
  arm_core(a, false);
  arm_core(b, false);
  CHECK(a.state() == FlightState::ARMED);

  PidGains g = b.gains(0);
  g.kp *= 4.0f;
  b.setGains(0, g);
  NEAR(b.gains(0).kp, g.kp, 1e-9);

  FlightInputs in = airborne_inputs(false);
  in.gyro_dps[0] = 100.0f;  // gira a la derecha sin que se pida
  a.step(in);
  b.step(in);
  CHECK(a.pidOutput()[0] < 0.0f);                       // corrige hacia la izquierda
  CHECK(b.pidOutput()[0] < a.pidOutput()[0]);           // con mas P, corrige mas

  // Modo angulo: con P de angulo 0, un stick de roll no pide velocidad.
  FlightCore c;
  arm_core(c, true);
  c.setAngleKp(0.0f);
  FlightInputs ia = airborne_inputs(true);
  ia.rc.roll = 0.5f;
  for (int i = 0; i < 50; i++) c.step(ia);
  NEAR(c.rateSetpoint()[0], 0.0f, 1e-6);
  c.setAngleKp(ANGLE_KP);
  for (int i = 0; i < 50; i++) c.step(ia);
  CHECK(c.rateSetpoint()[0] > 10.0f);
}

void run_hil_tests() {
  test_icm_decode();
  test_hil_frames();
  test_tuning();
  test_live_gains();
}
