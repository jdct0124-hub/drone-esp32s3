#include "hil_link.h"

#if HIL_MODE
#include "../control/dshot_frame.h"

struct ImuItem {
  uint32_t t_us;
  uint16_t seq;
  uint8_t regs[kIcmBurstLen];
};

static constexpr int kLineLen = 64;
static constexpr uint32_t kRxStackBytes = 4096;

static QueueHandle_t s_imu_q = nullptr;
static QueueHandle_t s_line_q = nullptr;
static volatile float s_vbat_pin_mv = 0.0f;
static volatile uint16_t s_last_seq = 0;
static volatile uint32_t s_errors = 0;
static portMUX_TYPE s_baro_mux = portMUX_INITIALIZER_UNLOCKED;
static BaroRaw s_baro = {};
static uint32_t s_baro_seq = 0;

static void dispatch(const HilParser &p) {
  const uint8_t *pl = hil_payload(&p);
  const uint8_t len = hil_len(&p);
  switch (hil_type(&p)) {
    case HIL_IMU: {
      if (len != sizeof(HilImu)) break;
      HilImu m;
      memcpy(&m, pl, sizeof(m));
      ImuItem it = {m.t_us, m.seq, {}};
      memcpy(it.regs, m.regs, sizeof(it.regs));
      s_vbat_pin_mv = m.vbat_pin_mv;
      if (xQueueSend(s_imu_q, &it, 0) != pdTRUE) s_errors = s_errors + 1;  // lazo atrasado
      break;
    }
    case HIL_BARO: {
      if (len != sizeof(HilBaro)) break;
      HilBaro b;
      memcpy(&b, pl, sizeof(b));
      portENTER_CRITICAL(&s_baro_mux);
      memcpy(s_baro.prom, b.prom, sizeof(s_baro.prom));
      s_baro.d1 = b.d1;
      s_baro.d2 = b.d2;
      s_baro_seq++;
      portEXIT_CRITICAL(&s_baro_mux);
      break;
    }
    case HIL_LINE: {
      char line[kLineLen] = {};
      memcpy(line, pl, len < kLineLen - 1 ? len : kLineLen - 1);
      xQueueSend(s_line_q, line, 0);
      break;
    }
    default:
      break;  // HIL_RC es solo para el SITL: aqui el mando llega por ESP-NOW
  }
}

static void rx_task(void *) {
  HilParser p;
  hil_parser_init(&p);
  for (;;) {
    int n = Serial.available();
    if (n <= 0) {
      vTaskDelay(1);
      continue;
    }
    while (n-- > 0) {
      const int c = Serial.read();
      if (c < 0) break;
      if (hil_parse_byte(&p, (uint8_t)c) == HIL_PARSE_FRAME) dispatch(p);
    }
    s_errors = s_errors + p.crc_errors;
    p.crc_errors = 0;
  }
}

bool hil_begin() {
  s_imu_q = xQueueCreate(16, sizeof(ImuItem));
  s_line_q = xQueueCreate(4, kLineLen);
  if (!s_imu_q || !s_line_q) return false;
  // Nucleo 0 (el lazo de vuelo esta en el 1), por debajo del Wi-Fi.
  return xTaskCreatePinnedToCore(rx_task, "hil_rx", kRxStackBytes, nullptr, 10, nullptr, 0) == pdPASS;
}

bool hil_wait_imu(ImuSample *out, uint32_t *t_us, uint32_t timeout_ms) {
  ImuItem it;
  if (xQueueReceive(s_imu_q, &it, pdMS_TO_TICKS(timeout_ms)) != pdTRUE) return false;
  s_last_seq = it.seq;
  *t_us = it.t_us;
  return icm42688_decode(it.regs, out);
}

static void send_frame(uint8_t type, const void *payload, uint8_t len) {
  uint8_t buf[HIL_MAX_PAYLOAD + HIL_OVERHEAD];
  const size_t n = hil_frame(type, payload, len, buf);
  Serial.write(buf, n);  // una sola escritura: el texto de la consola no la parte
}

void hil_send_motors(const uint16_t values[4]) {
  HilMotor m;
  m.seq = s_last_seq;
  for (int i = 0; i < 4; i++) m.dshot[i] = dshot_frame(values[i], false);
  send_frame(HIL_MOTOR, &m, sizeof(m));
}

void hil_send_debug(HilDebug *d) {
  d->seq = s_last_seq;
  send_frame(HIL_DEBUG, d, sizeof(*d));
}

float hil_vbat_pin_mv() { return s_vbat_pin_mv; }

bool hil_baro_latest(BaroRaw *out, uint32_t *seq) {
  portENTER_CRITICAL(&s_baro_mux);
  *out = s_baro;
  *seq = s_baro_seq;
  portEXIT_CRITICAL(&s_baro_mux);
  return *seq != 0;
}

bool hil_read_line(char *buf, size_t len) {
  char line[kLineLen];
  if (xQueueReceive(s_line_q, line, 0) != pdTRUE) return false;
  snprintf(buf, len, "%s", line);
  return true;
}

uint32_t hil_frame_errors() { return s_errors; }
#endif
