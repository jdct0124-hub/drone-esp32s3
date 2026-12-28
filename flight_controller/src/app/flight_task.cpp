#include "flight_task.h"

#include <SPI.h>
#include <esp_task_wdt.h>
#include <math.h>

#include "../config.h"
#include "../control/dshot_frame.h"
#include "../drivers/dshot.h"
#include "../drivers/icm42688.h"
#include "../drivers/ms5611.h"
#include "../hil/hil_link.h"
#include "../pins.h"

#if HIL_MODE
static constexpr uint32_t kImuTimeoutMs = HIL_IMU_TIMEOUT_MS;
#else
static constexpr uint32_t kImuTimeoutMs = IMU_TIMEOUT_MS;
#endif

static constexpr uint32_t kStackBytes = 6144;
static constexpr int kCalSamples = 1000;
static constexpr float kCalMaxStdDps = 1.5f;  // si se mueve mas, repite la calibracion

static TaskHandle_t s_task = nullptr;
#if !HIL_MODE
static Ms5611 s_baro;
static bool s_baro_present = false;
#endif
static RcLink *s_link = nullptr;
static Battery *s_batt = nullptr;
static Icm42688 s_imu;
static DshotOutput s_dshot;
static FlightCore s_core;

static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static FlightSnapshot s_snap = {};

// Prueba de motores (escrita por la consola, leida por la tarea de vuelo).
static float s_bench[4] = {0, 0, 0, 0};
static uint32_t s_bench_until_ms = 0;

// Ganancias pedidas por la consola; la tarea de vuelo las copia al nucleo.
static TuneState s_tune = {{PID_ROLL, PID_PITCH, PID_YAW}, ANGLE_KP, {ALT_KP, ALT_VEL_KP, ALT_VEL_KI}};
static bool s_gains_dirty = false;

#if !HIL_MODE
static void IRAM_ATTR imu_isr() {
  BaseType_t woken = pdFALSE;
  if (s_task) vTaskNotifyGiveFromISR(s_task, &woken);
  if (woken) portYIELD_FROM_ISR();
}
#endif

// Siguiente muestra del IMU: el chip (INT1 + SPI) o el simulador (HIL).
// t_us es el instante de la muestra. false = no llego o no es valida.
static bool imu_wait(ImuSample *s, uint32_t *t_us, uint32_t timeout_ms) {
#if HIL_MODE
  return hil_wait_imu(s, t_us, timeout_ms);
#else
  if (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(timeout_ms)) == 0) return false;
  *t_us = micros();
  return s_imu.read(s);
#endif
}

// Valores DShot 0..2047 hacia los ESC (o hacia el simulador).
static void motors_write(const uint16_t values[4]) {
#if HIL_MODE
  hil_send_motors(values);
#else
  s_dshot.write(values);
#endif
}

// Ultima lectura del barometro: el chip por I2C (su tarea) o el simulador.
static bool baro_latest(BaroRaw *raw, uint32_t *seq) {
#if HIL_MODE
  return hil_baro_latest(raw, seq);
#else
  return s_baro_present && s_baro.latest(raw, seq);
#endif
}

// Completa las entradas del barometro. Muestra nueva ~50 Hz; si deja de
// llegar, baro_ok cae y el modo altura se desactiva.
static void read_baro(FlightInputs *in, uint32_t now_ms) {
  static uint32_t last_seq = 0, last_ms = 0;
  BaroRaw raw;
  uint32_t seq;
  if (baro_latest(&raw, &seq) && seq != last_seq && ms5611_prom_ok(raw.prom)) {
    last_seq = seq;
    last_ms = now_ms;
    BaroSample b;
    ms5611_compute(raw.prom, raw.d1, raw.d2, &b);
    in->baro_new = true;
    in->baro_alt_m = alt_from_pressure((float)b.pressure_pa);
  }
  in->baro_ok = last_seq != 0 && (uint32_t)(now_ms - last_ms) < BARO_TIMEOUT_MS;
}

static void write_stop() {
  static const uint16_t stop[4] = {0, 0, 0, 0};
  motors_write(stop);
}

#if HIL_MODE
static void send_debug(const FlightInputs &in, uint16_t exec_us) {
  static uint32_t n = 0;
  if (++n % HIL_DEBUG_DIV) return;
  HilDebug d = {};
  d.state = (uint8_t)s_core.state();
  d.block = (uint8_t)s_core.armBlock();
  const Attitude a = s_core.attitude();
  d.att_deg[0] = a.roll_deg;
  d.att_deg[1] = a.pitch_deg;
  d.att_deg[2] = a.yaw_deg;
  for (int i = 0; i < 3; i++) {
    d.rate_sp[i] = s_core.rateSetpoint()[i];
    d.gyro_f[i] = s_core.gyroFiltered()[i];
    d.pid[i] = s_core.pidOutput()[i];
  }
  d.rc[0] = in.rc.throttle;
  d.rc[1] = in.rc.roll;
  d.rc[2] = in.rc.pitch;
  d.rc[3] = in.rc.yaw;
  d.rc_flags = (in.rc.arm ? RC_FLAG_ARM : 0) | (in.rc.angle_mode ? RC_FLAG_ANGLE : 0) |
               (in.rc.alt_hold ? RC_FLAG_ALT : 0);
  d.loop_us = exec_us;
  const AltHold &ah = s_core.altHold();
  d.alt[0] = s_core.altitude().h;
  d.alt[1] = s_core.altitude().vz;
  d.alt[2] = ah.target_h;
  d.alt[3] = s_core.throttleOut();
  d.alt_flags = (s_core.altActive() ? HIL_ALT_ACTIVE : 0) |
                (ah.state == AltState::FLYING ? HIL_ALT_FLYING : 0) |
                (s_core.baroOk() ? HIL_ALT_BARO_OK : 0) | (ah.holding ? HIL_ALT_HOLDING : 0);
  hil_send_debug(&d);
}
#endif

// Promedia el gyro en reposo para sacar su sesgo. Mientras tanto se manda
// "parado" a los ESC para que terminen su secuencia de armado.
static void calibrate(float bias_dps[3], float accel_g[3]) {
  for (;;) {
    double sum_g[3] = {0, 0, 0}, sum_g2[3] = {0, 0, 0}, sum_a[3] = {0, 0, 0};
    int n = 0;
    uint32_t timeouts = 0;
    while (n < kCalSamples) {
      ImuSample s;
      uint32_t t_us;
      const bool got = imu_wait(&s, &t_us, 5);
      if (!got && ++timeouts % 200 == 0) {
#if HIL_MODE
        Serial.println("[cal] esperando muestras del simulador (python simulator/run.py)");
#else
        Serial.println("[cal] no llegan interrupciones del IMU: revisa el cable de INT1");
#endif
      }
      if (got) {
        for (int i = 0; i < 3; i++) {
          sum_g[i] += s.gyro_dps[i];
          sum_g2[i] += (double)s.gyro_dps[i] * s.gyro_dps[i];
          sum_a[i] += s.accel_g[i];
        }
        n++;
      }
      write_stop();
    }
    float worst_std = 0.0f;
    for (int i = 0; i < 3; i++) {
      const double mean = sum_g[i] / n;
      const double var = sum_g2[i] / n - mean * mean;
      worst_std = fmaxf(worst_std, (float)sqrt(var > 0 ? var : 0));
      bias_dps[i] = (float)mean;
      accel_g[i] = (float)(sum_a[i] / n);
    }
    if (worst_std < kCalMaxStdDps) return;
    Serial.printf("[cal] el dron se movio (std %.2f dps), repitiendo\n", worst_std);
  }
}

static bool battery_ok() {
  if (!BATT_REQUIRED) return true;
  return s_batt->present() && s_batt->cellVolts() >= BATT_ARM_MIN_CELL_V;
}

static void flight_task(void *) {
  float bias[3], accel0[3];
  Serial.println("[cal] calibrando gyro: no muevas el dron...");
  calibrate(bias, accel0);
  Serial.printf("[cal] listo. sesgo gyro = %.2f %.2f %.2f dps\n", bias[0], bias[1], bias[2]);

  s_core.init(accel0, millis());

  // Watchdog: si este lazo se cuelga 1 s, reinicio. Ademas, al dejar de
  // llegar tramas DShot los ESC paran los motores por su cuenta.
  const esp_task_wdt_config_t wdt = {1000, (1u << 0), true};
  if (esp_task_wdt_reconfigure(&wdt) != ESP_OK || esp_task_wdt_add(nullptr) != ESP_OK) {
    Serial.println("[fc] AVISO: no se pudo registrar el watchdog");
  }

  uint32_t last_us = 0;
  bool has_last = false;
  uint32_t last_ok_ms = millis();
  uint32_t imu_errors = 0;
  bool imu_fault = false;
  ImuSample s = {};
  uint16_t loop_max = 0;

  for (;;) {
    uint32_t sample_us = 0;
    const bool ok = imu_wait(&s, &sample_us, 3);
    esp_task_wdt_reset();
    const uint32_t t0 = micros();
    const uint32_t now_ms = millis();

    if (ok) {
      last_ok_ms = now_ms;
    } else {
      imu_errors++;
    }
    // Sin IMU durante kImuTimeoutMs se corta todo hasta reiniciar.
    if ((uint32_t)(now_ms - last_ok_ms) > kImuTimeoutMs) imu_fault = true;
    // Un fallo aislado se salta: el ESC mantiene el ultimo valor 1 ms mas.
    if (!ok && !imu_fault) continue;

    portENTER_CRITICAL(&s_mux);
    const bool gains_dirty = s_gains_dirty;
    const TuneState tune = s_tune;
    s_gains_dirty = false;
    portEXIT_CRITICAL(&s_mux);
    if (gains_dirty) {
      for (int i = 0; i < 3; i++) s_core.setGains(i, tune.axis[i]);
      s_core.setAngleKp(tune.angle_kp);
      s_core.setAltGains(tune.alt.kp, tune.alt.vel_kp, tune.alt.vel_ki);
    }

    FlightInputs in = {};
    in.now_ms = now_ms;
    // dt con el instante de cada muestra (reloj del IMU o del simulador).
    in.dt = has_last ? (uint32_t)(sample_us - last_us) * 1e-6f : 1.0f / LOOP_HZ;
    if (ok) {
      last_us = sample_us;
      has_last = true;
    }
    for (int i = 0; i < 3; i++) {
      in.gyro_dps[i] = s.gyro_dps[i] - bias[i];
      in.accel_g[i] = s.accel_g[i];
    }
    RcCommand rc;
    if (s_link->latest(&rc)) {
      in.rc = {rc.throttle, rc.roll, rc.pitch, rc.yaw, rc.arm, rc.angle_mode, rc.alt_hold};
    }
    in.link_ok = s_link->linkOk(now_ms, LINK_TIMEOUT_MS);
    in.imu_fault = imu_fault;
    in.battery_ok = battery_ok();
    read_baro(&in, now_ms);

    float bench[4];
    portENTER_CRITICAL(&s_mux);
    const bool bench_on = (int32_t)(s_bench_until_ms - now_ms) > 0;
    for (int i = 0; i < 4; i++) bench[i] = s_bench[i];
    portEXIT_CRITICAL(&s_mux);
    in.bench_mode = bench_on;

    const FlightOutputs out = s_core.step(in);

    uint16_t dshot[4];
    const bool bench_drive = bench_on && s_core.state() == FlightState::DISARMED && !imu_fault;
    for (int i = 0; i < 4; i++) {
      if (out.motors_on) {
        dshot[i] = dshot_throttle(out.motor[i]);
      } else if (bench_drive && bench[i] > 0.0f) {
        dshot[i] = dshot_throttle(bench[i]);
      } else {
        dshot[i] = 0;
      }
    }
    motors_write(dshot);

    const uint32_t exec_us = micros() - t0;
    if (exec_us > loop_max) loop_max = (uint16_t)min<uint32_t>(exec_us, 65535);
#if HIL_MODE
    send_debug(in, (uint16_t)min<uint32_t>(exec_us, 65535));
#endif

    portENTER_CRITICAL(&s_mux);
    s_snap.state = s_core.state();
    s_snap.block = s_core.armBlock();
    s_snap.att = s_core.attitude();
    for (int i = 0; i < 3; i++) s_snap.gyro_dps[i] = s_core.gyroFiltered()[i];
    for (int i = 0; i < 4; i++) s_snap.motor[i] = out.motors_on ? out.motor[i] : (bench_drive ? bench[i] : 0.0f);
    s_snap.imu_temp_c = s.temp_c;
    s_snap.alt_m = s_core.altitude().h;
    s_snap.baro_ok = s_core.baroOk();
    s_snap.alt_active = s_core.altActive();
    if (loop_max > s_snap.loop_us_max) s_snap.loop_us_max = loop_max;
    s_snap.imu_errors = imu_errors;
    s_snap.dshot_dropped = s_dshot.dropped();
    s_snap.imu_ready = true;
    s_snap.imu_fault = imu_fault;
    portEXIT_CRITICAL(&s_mux);
    loop_max = 0;
  }
}

bool flight_start(RcLink *link, Battery *battery) {
  s_link = link;
  s_batt = battery;

#if HIL_MODE
  // Sin IMU ni ESC: el simulador los reemplaza por el puerto serie.
  if (!hil_begin()) {
    Serial.println("[fc] ERROR iniciando el enlace HIL");
    return false;
  }
#else
  static const int motor_pins[4] = {PIN_MOTOR1, PIN_MOTOR2, PIN_MOTOR3, PIN_MOTOR4};
  if (!s_dshot.begin(motor_pins, DSHOT_KBPS)) {
    Serial.println("[fc] ERROR iniciando RMT/DShot");
    return false;
  }

  // Barometro: opcional. Sin el, el dron vuela igual pero no mantiene altura.
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, 400000);
  s_baro_present = BARO_ENABLED && s_baro.begin(Wire, BARO_I2C_ADDR);
  if (s_baro_present) {
    s_baro.startTask();
  } else if (BARO_ENABLED) {
    Serial.println("[baro] el MS5611 no responde (I2C 8/9): el modo altura no estara disponible");
  }

  SPI.begin(PIN_IMU_SCK, PIN_IMU_MISO, PIN_IMU_MOSI, PIN_IMU_CS);
  if (!s_imu.begin(SPI, PIN_IMU_CS)) {
    Serial.printf("[fc] ERROR: IMU no responde (WHO_AM_I = 0x%02X, esperado 0x47)\n", s_imu.whoami());
    return false;
  }
#endif

  s_snap.state = FlightState::DISARMED;
  s_snap.block = ArmBlock::IMU_NOT_READY;

  xTaskCreatePinnedToCore(flight_task, "flight", kStackBytes, nullptr,
                          configMAX_PRIORITIES - 2, &s_task, 1);
#if !HIL_MODE
  pinMode(PIN_IMU_INT1, INPUT);
  attachInterrupt(digitalPinToInterrupt(PIN_IMU_INT1), imu_isr, RISING);
#endif
  return true;
}

FlightSnapshot flight_snapshot(bool reset_loop_max) {
  portENTER_CRITICAL(&s_mux);
  FlightSnapshot copy = s_snap;
  if (reset_loop_max) s_snap.loop_us_max = 0;
  portEXIT_CRITICAL(&s_mux);
  // uxTaskGetStackHighWaterMark devuelve bytes en ESP-IDF.
  copy.stack_free_bytes = s_task ? uxTaskGetStackHighWaterMark(s_task) : 0;
  return copy;
}

bool flight_bench_motor(int motor, float fraction, uint32_t duration_ms) {
  if (motor < 0 || motor > 4) return false;
  if (flight_snapshot(false).state != FlightState::DISARMED) return false;
  const float f = constrain(fraction, 0.0f, MOTOR_TEST_MAX);
  portENTER_CRITICAL(&s_mux);
  for (int i = 0; i < 4; i++) s_bench[i] = (motor == 0 || motor == i + 1) ? f : 0.0f;
  s_bench_until_ms = millis() + duration_ms;
  portEXIT_CRITICAL(&s_mux);
  return true;
}

void flight_bench_stop() {
  portENTER_CRITICAL(&s_mux);
  for (int i = 0; i < 4; i++) s_bench[i] = 0.0f;
  s_bench_until_ms = millis();
  portEXIT_CRITICAL(&s_mux);
}

bool flight_tune(const TuneCmd &cmd) {
  if (cmd.kind == TuneKind::SHOW) return true;
  portENTER_CRITICAL(&s_mux);
  tune_apply(cmd, &s_tune);
  s_gains_dirty = true;
  portEXIT_CRITICAL(&s_mux);
  return true;
}

TuneState flight_gains() {
  portENTER_CRITICAL(&s_mux);
  const TuneState copy = s_tune;
  portEXIT_CRITICAL(&s_mux);
  return copy;
}
