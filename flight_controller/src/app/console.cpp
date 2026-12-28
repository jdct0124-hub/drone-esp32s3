#include "console.h"

#include <Arduino.h>

#include "../config.h"
#include "../hil/hil_link.h"
#include "flight_task.h"

static const char *state_name(FlightState s) {
  switch (s) {
    case FlightState::DISARMED: return "DESARMADO";
    case FlightState::ARMED: return "ARMADO";
    case FlightState::FAILSAFE: return "FAILSAFE";
  }
  return "?";
}

static const char *block_name(ArmBlock b) {
  switch (b) {
    case ArmBlock::NONE: return "listo para armar";
    case ArmBlock::NO_LINK: return "sin enlace con el transmisor";
    case ArmBlock::THROTTLE_HIGH: return "throttle no esta abajo";
    case ArmBlock::TILTED: return "dron inclinado";
    case ArmBlock::IMU_NOT_READY: return "IMU calibrando";
    case ArmBlock::BATTERY_LOW: return "bateria baja o no conectada";
    case ArmBlock::BENCH_MODE: return "prueba de motores activa";
    case ArmBlock::IMU_FAULT: return "FALLA DE IMU (reinicia)";
    case ArmBlock::NO_BARO: return "modo altura sin barometro";
  }
  return "?";
}

static bool s_imu_stream = false;
static uint32_t s_last_stream_ms = 0;

static void print_status(RcLink &link, Battery &battery) {
  const FlightSnapshot s = flight_snapshot(true);
  Serial.printf("estado: %s | bloqueo: %s\n", state_name(s.state), block_name(s.block));
  Serial.printf("actitud: roll %.1f  pitch %.1f  yaw %.1f  (inclinacion %.1f) grados\n",
                s.att.roll_deg, s.att.pitch_deg, s.att.yaw_deg, s.att.tilt_deg);
  Serial.printf("bateria: %.2f V (%.2f V/celda)\n", battery.volts(), battery.cellVolts());
  Serial.printf("altura: %.2f m | barometro %s | modo altura %s\n", s.alt_m, s.baro_ok ? "ok" : "SIN DATOS",
                s.alt_active ? "activo" : "no");
  Serial.printf("enlace: %s, calidad %u%% | ESP-NOW recibidos %lu, descartados %lu\n",
                link.bound() ? "enlazado" : "esperando transmisor", link.quality(),
                (unsigned long)link.rawRx(), (unsigned long)link.badRx());
  RcCommand rc;
  if (link.latest(&rc)) {
    Serial.printf("mando: thr %.2f roll %+.2f pitch %+.2f yaw %+.2f | armar %d | modo %s%s\n",
                  rc.throttle, rc.roll, rc.pitch, rc.yaw, rc.arm, rc.angle_mode ? "angulo" : "acro",
                  rc.alt_hold ? " + altura" : "");
  }
  Serial.printf("lazo: max %u us de %u us | errores IMU %lu | DShot perdidas %lu | pila libre %lu B\n",
                s.loop_us_max, 1000000u / LOOP_HZ, (unsigned long)s.imu_errors,
                (unsigned long)s.dshot_dropped, (unsigned long)s.stack_free_bytes);
#if HIL_MODE
  Serial.printf("HIL: tramas con error o descartadas %lu\n", (unsigned long)hil_frame_errors());
#endif
  Serial.printf("motores: %.2f %.2f %.2f %.2f | temp IMU %.1f C\n",
                s.motor[0], s.motor[1], s.motor[2], s.motor[3], s.imu_temp_c);
}

static void handle_pid(const char *args) {
  TuneCmd cmd;
  char err[96];
  if (!tune_parse(args, &cmd, err, sizeof(err))) {
    Serial.println(err);
    return;
  }
  flight_tune(cmd);
  char out[256];
  tune_format(flight_gains(), out, sizeof(out));
  Serial.print(out);
}

static void handle_line(char *line, RcLink &link, Battery &battery) {
  char *cmd = strtok(line, " ");
  if (!cmd) return;

  if (!strcmp(cmd, "status")) {
    print_status(link, battery);
  } else if (!strcmp(cmd, "imu")) {
    s_imu_stream = !s_imu_stream;
    Serial.println(s_imu_stream
        ? "imu: inclina a la DERECHA -> roll +, nariz ARRIBA -> pitch +, gira a la DERECHA -> gz +"
        : "imu: detenido");
  } else if (!strcmp(cmd, "motor")) {
    const char *a = strtok(nullptr, " ");
    const char *b = strtok(nullptr, " ");
    if (!a || !b) {
      Serial.println("uso: motor <0-4> <porcentaje>   (SIN HELICES)");
      return;
    }
    const int m = atoi(a);
    const float pct = atof(b);
    if (flight_bench_motor(m, pct / 100.0f, 3000)) {
      Serial.printf("motor %d al %.0f%% por 3 s (tope %.0f%%)\n", m,
                    min(pct, MOTOR_TEST_MAX * 100.0f), MOTOR_TEST_MAX * 100.0f);
    } else {
      Serial.println("rechazado: solo con el dron desarmado y motor 0..4");
    }
  } else if (!strcmp(cmd, "stop")) {
    flight_bench_stop();
    Serial.println("motores detenidos");
  } else if (!strcmp(cmd, "pid")) {
    handle_pid(strtok(nullptr, ""));
  } else {
    Serial.println("comandos: status | imu | motor <0-4> <pct> | stop | pid [eje kp ki kd [kff]]");
  }
}

void console_poll(RcLink &link, Battery &battery) {
#if HIL_MODE
  // El puerto serie lo lee el enlace HIL; las lineas llegan como tramas.
  char line[64];
  while (hil_read_line(line, sizeof(line))) handle_line(line, link, battery);
#else
  static char buf[64];
  static size_t len = 0;
  while (Serial.available()) {
    const char c = (char)Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      buf[len] = '\0';
      handle_line(buf, link, battery);
      len = 0;
    } else if (len < sizeof(buf) - 1) {
      buf[len++] = c;
    }
  }
#endif

  const uint32_t now = millis();
  if (s_imu_stream && now - s_last_stream_ms >= 100) {
    s_last_stream_ms = now;
    const FlightSnapshot s = flight_snapshot(false);
    Serial.printf("roll %6.1f pitch %6.1f yaw %6.1f | gx %6.1f gy %6.1f gz %6.1f\n",
                  s.att.roll_deg, s.att.pitch_deg, s.att.yaw_deg,
                  s.gyro_dps[0], s.gyro_dps[1], s.gyro_dps[2]);
  }
}
