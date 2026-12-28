#include "web_rc.h"

#include <Arduino.h>
#include <esp_http_server.h>

#include "web_page.h"

// Mensaje de la pagina (little-endian): u16 throttle, i16 roll, pitch, yaw, u8 flags.
static constexpr size_t kRcMsgLen = 9;
// Hacia la pagina: u8 telem_ok, state, block, link%, u16 vbat_mv,
// i16 roll_cdeg, pitch_cdeg, yaw_cdeg, u16 loop_us, i16 alt_dm.
static constexpr size_t kTelemMsgLen = 16;

static httpd_handle_t s_server = nullptr;
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static WebRc s_rc = {};
static bool s_has_rc = false;
static volatile int s_owner_fd = -1;
static uint8_t s_telem[kTelemMsgLen];
static volatile uint32_t s_connects = 0, s_msgs = 0, s_bad = 0;

static esp_err_t page_handler(httpd_req_t *req) {
  httpd_resp_set_type(req, "text/html; charset=utf-8");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  return httpd_resp_send(req, kWebPage, HTTPD_RESP_USE_STRLEN);
}

static int16_t clamp16(int16_t v, int16_t lim) { return v < -lim ? -lim : (v > lim ? lim : v); }

static esp_err_t ws_handler(httpd_req_t *req) {
  const int fd = httpd_req_to_sockfd(req);
  if (req->method == HTTP_GET) return ESP_OK;  // handshake
  uint8_t buf[16];
  httpd_ws_frame_t f = {};
  f.payload = buf;
  const esp_err_t err = httpd_ws_recv_frame(req, &f, sizeof(buf));
  if (err != ESP_OK) {
    s_bad = s_bad + 1;
    return err;
  }
  if (f.type != HTTPD_WS_TYPE_BINARY || f.len != kRcMsgLen) {
    s_bad = s_bad + 1;
    return ESP_OK;
  }
  // El control es del primer celular que manda sticks; pasa a otro solo si
  // ese se desconecta. (No se usa el handshake: el ESP-IDF no siempre llama
  // al handler en ese momento.)
  const int owner = s_owner_fd;
  if (owner != fd) {
    if (owner >= 0 && httpd_ws_get_fd_info(s_server, owner) == HTTPD_WS_CLIENT_WEBSOCKET) {
      s_bad = s_bad + 1;
      return ESP_OK;
    }
    s_owner_fd = fd;
    s_connects = s_connects + 1;
  }
  s_msgs = s_msgs + 1;

  WebRc rc;
  rc.throttle = (uint16_t)(buf[0] | (buf[1] << 8));
  if (rc.throttle > RC_THROTTLE_MAX) rc.throttle = RC_THROTTLE_MAX;
  rc.roll = clamp16((int16_t)(buf[2] | (buf[3] << 8)), RC_STICK_MAX);
  rc.pitch = clamp16((int16_t)(buf[4] | (buf[5] << 8)), RC_STICK_MAX);
  rc.yaw = clamp16((int16_t)(buf[6] | (buf[7] << 8)), RC_STICK_MAX);
  rc.flags = buf[8] & (RC_FLAG_ARM | RC_FLAG_ANGLE | RC_FLAG_ALT);
  rc.rx_ms = millis();
  portENTER_CRITICAL(&s_mux);
  s_rc = rc;
  s_has_rc = true;
  portEXIT_CRITICAL(&s_mux);
  return ESP_OK;
}

// Corre en la tarea del servidor (httpd_queue_work): ahi es seguro enviar.
static void send_telem_work(void *) {
  const int fd = s_owner_fd;
  if (fd < 0) return;
  if (httpd_ws_get_fd_info(s_server, fd) != HTTPD_WS_CLIENT_WEBSOCKET) {
    s_owner_fd = -1;
    return;
  }
  uint8_t copy[kTelemMsgLen];
  portENTER_CRITICAL(&s_mux);
  memcpy(copy, s_telem, sizeof(copy));
  portEXIT_CRITICAL(&s_mux);
  httpd_ws_frame_t f = {};
  f.type = HTTPD_WS_TYPE_BINARY;
  f.payload = copy;
  f.len = sizeof(copy);
  httpd_ws_send_frame_async(s_server, fd, &f);
}

bool web_rc_begin() {
  httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
  cfg.lru_purge_enable = true;  // celulares que se van sin cerrar
  if (httpd_start(&s_server, &cfg) != ESP_OK) return false;

  httpd_uri_t page = {};
  page.uri = "/";
  page.method = HTTP_GET;
  page.handler = page_handler;
  httpd_uri_t ws = {};
  ws.uri = "/ws";
  ws.method = HTTP_GET;
  ws.handler = ws_handler;
  ws.is_websocket = true;
  return httpd_register_uri_handler(s_server, &page) == ESP_OK &&
         httpd_register_uri_handler(s_server, &ws) == ESP_OK;
}

bool web_rc_latest(WebRc *out, uint32_t now_ms, uint32_t timeout_ms) {
  portENTER_CRITICAL(&s_mux);
  const bool has = s_has_rc;
  *out = s_rc;
  portEXIT_CRITICAL(&s_mux);
  return has && (uint32_t)(now_ms - out->rx_ms) <= timeout_ms;
}

static void put16(uint8_t *p, uint16_t v) {
  p[0] = (uint8_t)(v & 0xFF);
  p[1] = (uint8_t)(v >> 8);
}

void web_rc_push(const TelemPacket *t, bool telem_ok) {
  if (!s_server || s_owner_fd < 0) return;
  portENTER_CRITICAL(&s_mux);
  s_telem[0] = telem_ok ? 1 : 0;
  s_telem[1] = t->state;
  s_telem[2] = t->arm_block;
  s_telem[3] = t->link_quality;
  put16(&s_telem[4], t->vbat_mv);
  put16(&s_telem[6], (uint16_t)t->roll_cdeg);
  put16(&s_telem[8], (uint16_t)t->pitch_cdeg);
  put16(&s_telem[10], (uint16_t)t->yaw_cdeg);
  put16(&s_telem[12], t->loop_us_max);
  put16(&s_telem[14], (uint16_t)t->alt_dm);
  portEXIT_CRITICAL(&s_mux);
  httpd_queue_work(s_server, send_telem_work, nullptr);
}

void web_rc_stats(uint32_t *connects, uint32_t *msgs, uint32_t *bad) {
  *connects = s_connects;
  *msgs = s_msgs;
  *bad = s_bad;
}
