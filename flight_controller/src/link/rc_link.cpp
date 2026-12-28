#include "rc_link.h"

#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>

RcLink *RcLink::instance_ = nullptr;

static constexpr uint32_t kExpectedRcHz = 100;

bool RcLink::begin() {
  instance_ = this;
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  // Sin ahorro de energia: el modem-sleep anade decenas de ms de latencia.
  (void)esp_wifi_set_ps(WIFI_PS_NONE);  // si falla solo sube la latencia
  if (esp_wifi_set_channel(LINK_WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE) != ESP_OK) return false;
  if (esp_now_init() != ESP_OK) return false;
  return esp_now_register_recv_cb(&RcLink::onRecv) == ESP_OK;
}

void RcLink::onRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  if (instance_ && info && data) instance_->handle(info->src_addr, data, len);
}

void RcLink::handle(const uint8_t *mac, const uint8_t *data, int len) {
  raw_rx_ = raw_rx_ + 1;
  if (!link_valid(data, (size_t)len, sizeof(RcPacket), PKT_RC)) {
    bad_rx_ = bad_rx_ + 1;
    return;
  }

  // Se enlaza al primer transmisor valido y desde ahi ignora a los demas
  // (hasta reiniciar el dron).
  if (bound_ && memcmp(mac, tx_mac_, 6) != 0) return;

  RcPacket p;
  memcpy(&p, data, sizeof(p));

  // Descarta paquetes repetidos o viejos (el seq da la vuelta en 65535).
  // Tras 500 ms de silencio se acepta cualquier seq: el transmisor pudo
  // reiniciarse y volver a contar desde 0.
  const uint32_t now = millis();
  const bool stale = (uint32_t)(now - cmd_.rx_ms) > 500;
  if (bound_ && !stale && (int16_t)(p.seq - last_seq_) <= 0) return;

  RcCommand c;
  c.throttle = constrain(p.throttle, 0, RC_THROTTLE_MAX) / (float)RC_THROTTLE_MAX;
  c.roll = constrain(p.roll, -RC_STICK_MAX, RC_STICK_MAX) / (float)RC_STICK_MAX;
  c.pitch = constrain(p.pitch, -RC_STICK_MAX, RC_STICK_MAX) / (float)RC_STICK_MAX;
  c.yaw = constrain(p.yaw, -RC_STICK_MAX, RC_STICK_MAX) / (float)RC_STICK_MAX;
  c.arm = p.flags & RC_FLAG_ARM;
  c.angle_mode = p.flags & RC_FLAG_ANGLE;
  c.alt_hold = p.flags & RC_FLAG_ALT;
  c.rx_ms = now;

  portENTER_CRITICAL(&mux_);
  if (!bound_) {
    memcpy(tx_mac_, mac, 6);
    bound_ = true;
  }
  last_seq_ = p.seq;
  cmd_ = c;
  has_cmd_ = true;
  portEXIT_CRITICAL(&mux_);
  rx_count_ = rx_count_ + 1;
}

bool RcLink::latest(RcCommand *out) {
  portENTER_CRITICAL(&mux_);
  const bool ok = has_cmd_;
  *out = cmd_;
  portEXIT_CRITICAL(&mux_);
  return ok;
}

bool RcLink::linkOk(uint32_t now_ms, uint32_t timeout_ms) {
  RcCommand c;
  if (!latest(&c)) return false;
  return (uint32_t)(now_ms - c.rx_ms) < timeout_ms;
}

uint8_t RcLink::updateQuality() {
  const uint32_t n = rx_count_;
  rx_count_ = 0;
  quality_ = (uint8_t)min<uint32_t>(100, n * 100 / kExpectedRcHz);
  return quality_;
}

void RcLink::sendTelemetry(TelemPacket *pkt) {
  if (!bound_) return;
  if (!peer_added_) {
    esp_now_peer_info_t peer = {};
    memcpy(peer.peer_addr, tx_mac_, 6);
    peer.channel = LINK_WIFI_CHANNEL;
    peer.ifidx = WIFI_IF_STA;
    peer.encrypt = false;
    if (esp_now_add_peer(&peer) != ESP_OK) return;
    peer_added_ = true;
  }
  pkt->type = PKT_TELEM;
  pkt->ver = LINK_PROTO_VER;
  pkt->net_id = LINK_NET_ID;
  pkt->seq = telem_seq_++;
  link_seal(pkt, sizeof(*pkt));
  esp_now_send(tx_mac_, (const uint8_t *)pkt, sizeof(*pkt));
}
