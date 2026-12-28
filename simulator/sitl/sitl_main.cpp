// SITL (software-in-the-loop): el mismo nucleo de control del ESP32-S3
// (FlightCore, decodificador del IMU, tramas DShot, comando pid) compilado
// para el PC. Habla el protocolo HIL por stdin/stdout, asi el simulador lo
// trata igual que a la placa. Sirve para probar sin hardware.
//
// Diferencias con la placa: el mando llega como trama HIL_RC (en la placa
// llega por ESP-NOW) y el reloj es el del simulador.
#include <stdio.h>
#include <string.h>

#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#define read_fd _read
#else
#include <unistd.h>
#define read_fd read
#endif

#include "../../flight_controller/src/common/hil_protocol.h"
#include "../../flight_controller/src/config.h"
#include "../../flight_controller/src/control/dshot_frame.h"
#include "../../flight_controller/src/control/filters.h"
#include "../../flight_controller/src/control/flight_core.h"
#include "../../flight_controller/src/control/tuning.h"
#include "../../flight_controller/src/drivers/icm42688_decode.h"
#include "../../flight_controller/src/drivers/ms5611_math.h"

static constexpr int kCalSamples = 1000;

struct Sitl {
  FlightCore core;
  bool calibrated = false;
  int cal_n = 0;
  double cal_gyro[3] = {0, 0, 0}, cal_acc[3] = {0, 0, 0};
  float bias[3] = {0, 0, 0};
  uint32_t last_us = 0;
  bool has_last = false;
  HilRc rc = {};
  bool has_rc = false;
  uint32_t rc_ms = 0;
  bool baro_pending = false;
  float baro_alt = 0.0f;
  uint32_t baro_ms = 0;
  bool baro_seen = false;
  uint32_t now_ms = 0;
  uint16_t seq = 0;
  uint32_t loops = 0;
  Pt1 batt{};
  bool batt_primed = false;
  TuneState tune = {{PID_ROLL, PID_PITCH, PID_YAW}, ANGLE_KP, {ALT_KP, ALT_VEL_KP, ALT_VEL_KI}};
};

static void send(uint8_t type, const void *payload, uint8_t len) {
  uint8_t buf[HIL_MAX_PAYLOAD + HIL_OVERHEAD];
  fwrite(buf, 1, hil_frame(type, payload, len, buf), stdout);
}

static void send_motors(const Sitl &s, const uint16_t v[4]) {
  HilMotor m;
  m.seq = s.seq;
  for (int i = 0; i < 4; i++) m.dshot[i] = dshot_frame(v[i], false);
  send(HIL_MOTOR, &m, sizeof(m));
}

static RcInput rc_input(const HilRc &r) {
  RcInput in;
  in.throttle = r.throttle / (float)RC_THROTTLE_MAX;
  in.roll = r.roll / (float)RC_STICK_MAX;
  in.pitch = r.pitch / (float)RC_STICK_MAX;
  in.yaw = r.yaw / (float)RC_STICK_MAX;
  in.arm = r.flags & RC_FLAG_ARM;
  in.angle_mode = r.flags & RC_FLAG_ANGLE;
  in.alt_hold = r.flags & RC_FLAG_ALT;
  return in;
}

static bool battery_ok(Sitl &s, float pin_mv) {
  const float v = pin_mv * BATT_DIVIDER * BATT_CAL / 1000.0f;
  if (!s.batt_primed) {
    pt1_init(&s.batt, 1.0f, 1.0f / LOOP_HZ);
    s.batt.y = v;
    s.batt_primed = true;
  }
  const float cell = pt1_apply(&s.batt, v) / BATT_CELLS;
  return !BATT_REQUIRED || cell >= BATT_ARM_MIN_CELL_V;
}

static void send_debug(Sitl &s, const FlightInputs &in) {
  if (++s.loops % HIL_DEBUG_DIV) return;
  HilDebug d = {};
  d.seq = s.seq;
  d.state = (uint8_t)s.core.state();
  d.block = (uint8_t)s.core.armBlock();
  const Attitude a = s.core.attitude();
  d.att_deg[0] = a.roll_deg;
  d.att_deg[1] = a.pitch_deg;
  d.att_deg[2] = a.yaw_deg;
  for (int i = 0; i < 3; i++) {
    d.rate_sp[i] = s.core.rateSetpoint()[i];
    d.gyro_f[i] = s.core.gyroFiltered()[i];
    d.pid[i] = s.core.pidOutput()[i];
  }
  d.rc[0] = in.rc.throttle;
  d.rc[1] = in.rc.roll;
  d.rc[2] = in.rc.pitch;
  d.rc[3] = in.rc.yaw;
  d.rc_flags = (in.rc.arm ? RC_FLAG_ARM : 0) | (in.rc.angle_mode ? RC_FLAG_ANGLE : 0) |
               (in.rc.alt_hold ? RC_FLAG_ALT : 0);
  const AltHold &ah = s.core.altHold();
  d.alt[0] = s.core.altitude().h;
  d.alt[1] = s.core.altitude().vz;
  d.alt[2] = ah.target_h;
  d.alt[3] = s.core.throttleOut();
  d.alt_flags = (s.core.altActive() ? HIL_ALT_ACTIVE : 0) |
                (ah.state == AltState::FLYING ? HIL_ALT_FLYING : 0) |
                (s.core.baroOk() ? HIL_ALT_BARO_OK : 0) | (ah.holding ? HIL_ALT_HOLDING : 0);
  send(HIL_DEBUG, &d, sizeof(d));
}

static void on_imu(Sitl &s, const HilImu &m) {
  s.seq = m.seq;
  s.now_ms = m.t_us / 1000u;
  ImuSample smp;
  if (!icm42688_decode(m.regs, &smp)) return;

  if (!s.calibrated) {
    for (int i = 0; i < 3; i++) {
      s.cal_gyro[i] += smp.gyro_dps[i];
      s.cal_acc[i] += smp.accel_g[i];
    }
    static const uint16_t stop[4] = {0, 0, 0, 0};
    send_motors(s, stop);
    if (++s.cal_n < kCalSamples) return;
    float acc0[3];
    for (int i = 0; i < 3; i++) {
      s.bias[i] = (float)(s.cal_gyro[i] / kCalSamples);
      acc0[i] = (float)(s.cal_acc[i] / kCalSamples);
    }
    s.core.init(acc0, s.now_ms);
    s.calibrated = true;
    printf("[cal] listo. sesgo gyro = %.2f %.2f %.2f dps\n", s.bias[0], s.bias[1], s.bias[2]);
    return;
  }

  FlightInputs in = {};
  in.now_ms = s.now_ms;
  in.dt = s.has_last ? (uint32_t)(m.t_us - s.last_us) * 1e-6f : 1.0f / LOOP_HZ;
  s.last_us = m.t_us;
  s.has_last = true;
  for (int i = 0; i < 3; i++) {
    in.gyro_dps[i] = smp.gyro_dps[i] - s.bias[i];
    in.accel_g[i] = smp.accel_g[i];
  }
  if (s.has_rc) in.rc = rc_input(s.rc);
  in.link_ok = s.has_rc && (uint32_t)(s.now_ms - s.rc_ms) <= LINK_TIMEOUT_MS;
  in.battery_ok = battery_ok(s, m.vbat_pin_mv);
  in.baro_new = s.baro_pending;
  in.baro_alt_m = s.baro_alt;
  in.baro_ok = s.baro_seen && (uint32_t)(s.now_ms - s.baro_ms) < BARO_TIMEOUT_MS;
  s.baro_pending = false;

  const FlightOutputs out = s.core.step(in);
  uint16_t v[4];
  for (int i = 0; i < 4; i++) v[i] = out.motors_on ? dshot_throttle(out.motor[i]) : 0;
  send_motors(s, v);
  send_debug(s, in);
}

static void on_line(Sitl &s, const char *line) {
  char buf[96];
  snprintf(buf, sizeof(buf), "%s", line);
  char *cmd = strtok(buf, " ");
  if (!cmd) return;
  if (!strcmp(cmd, "pid")) {
    TuneCmd c;
    char err[96];
    if (!tune_parse(strtok(nullptr, ""), &c, err, sizeof(err))) {
      printf("%s\n", err);
      return;
    }
    tune_apply(c, &s.tune);
    for (int i = 0; i < 3; i++) s.core.setGains(i, s.tune.axis[i]);
    s.core.setAngleKp(s.tune.angle_kp);
    s.core.setAltGains(s.tune.alt.kp, s.tune.alt.vel_kp, s.tune.alt.vel_ki);
    char out[256];
    tune_format(s.tune, out, sizeof(out));
    fputs(out, stdout);
  } else if (!strcmp(cmd, "status")) {
    const Attitude a = s.core.attitude();
    printf("SITL | estado %d bloqueo %d | roll %.1f pitch %.1f yaw %.1f\n",
           (int)s.core.state(), (int)s.core.armBlock(), a.roll_deg, a.pitch_deg, a.yaw_deg);
  } else {
    printf("SITL: comandos status | pid\n");
  }
}

static void dispatch(Sitl &s, const HilParser &p) {
  const uint8_t len = hil_len(&p);
  const uint8_t *pl = hil_payload(&p);
  if (hil_type(&p) == HIL_IMU && len == sizeof(HilImu)) {
    HilImu m;
    memcpy(&m, pl, sizeof(m));
    on_imu(s, m);
  } else if (hil_type(&p) == HIL_RC && len == sizeof(HilRc)) {
    memcpy(&s.rc, pl, sizeof(s.rc));
    s.has_rc = true;
    s.rc_ms = s.now_ms;
  } else if (hil_type(&p) == HIL_BARO && len == sizeof(HilBaro)) {
    HilBaro b;
    memcpy(&b, pl, sizeof(b));
    if (ms5611_prom_ok(b.prom)) {  // lo mismo que exige el driver real
      BaroSample bs;
      ms5611_compute(b.prom, b.d1, b.d2, &bs);
      s.baro_alt = alt_from_pressure((float)bs.pressure_pa);
      s.baro_pending = true;
      s.baro_seen = true;
      s.baro_ms = s.now_ms;
    }
  } else if (hil_type(&p) == HIL_LINE) {
    char line[HIL_MAX_PAYLOAD + 1] = {};
    memcpy(line, pl, len);
    on_line(s, line);
  }
}

int main() {
#ifdef _WIN32
  _setmode(_fileno(stdin), _O_BINARY);
  _setmode(_fileno(stdout), _O_BINARY);
#endif
  static Sitl s;
  const float acc0[3] = {0, 0, -1};
  s.core.init(acc0, 0);
  printf("=== SITL: controlador de vuelo en el PC ===\n[cal] calibrando gyro...\n");
  fflush(stdout);

  HilParser p;
  hil_parser_init(&p);
  uint8_t buf[4096];
  for (;;) {
    const int n = (int)read_fd(0, buf, sizeof(buf));
    if (n <= 0) break;  // el simulador cerro la tuberia
    for (int i = 0; i < n; i++) {
      if (hil_parse_byte(&p, buf[i]) == HIL_PARSE_FRAME) dispatch(s, p);
    }
    fflush(stdout);
  }
  return 0;
}
