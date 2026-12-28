// Enlace de radio con el transmisor por ESP-NOW.
// El callback de recepcion corre en la tarea Wi-Fi (nucleo 0); el lazo de
// vuelo (nucleo 1) lee la ultima orden con latest(), protegida por spinlock.
#pragma once
#include <Arduino.h>
#include <esp_now.h>

#include "../common/protocol.h"

struct RcCommand {
  float throttle;     // 0..1
  float roll;         // -1..1
  float pitch;        // -1..1 (positivo = nariz arriba)
  float yaw;          // -1..1 (positivo = nariz a la derecha)
  bool arm;
  bool angle_mode;
  bool alt_hold;
  uint32_t rx_ms;     // millis() del ultimo paquete valido
};

class RcLink {
 public:
  bool begin();
  // Copia la ultima orden valida. Devuelve false si nunca llego ninguna.
  bool latest(RcCommand *out);
  bool linkOk(uint32_t now_ms, uint32_t timeout_ms);
  // Llamar una vez por segundo: % de paquetes esperados (100 Hz) recibidos.
  uint8_t updateQuality();
  uint8_t quality() const { return quality_; }
  bool bound() const { return bound_; }
  // Diagnostico: todo lo que llego por ESP-NOW y lo que se descarto.
  uint32_t rawRx() const { return raw_rx_; }
  uint32_t badRx() const { return bad_rx_; }
  void sendTelemetry(TelemPacket *pkt);

 private:
  static void onRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len);
  void handle(const uint8_t *mac, const uint8_t *data, int len);

  static RcLink *instance_;
  portMUX_TYPE mux_ = portMUX_INITIALIZER_UNLOCKED;
  RcCommand cmd_{};
  bool has_cmd_ = false;
  bool bound_ = false;
  bool peer_added_ = false;
  uint8_t tx_mac_[6] = {0};
  uint16_t last_seq_ = 0;
  volatile uint32_t rx_count_ = 0;
  volatile uint32_t raw_rx_ = 0;
  volatile uint32_t bad_rx_ = 0;
  uint8_t quality_ = 0;
  uint16_t telem_seq_ = 0;
};
