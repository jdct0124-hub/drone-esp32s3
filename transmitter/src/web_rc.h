// Mando por pagina web: servidor HTTP + WebSocket del ESP-IDF (sin librerias).
// La pagina manda los sticks a 50 Hz; el ESP32 los reenvia por ESP-NOW.
// Solo un celular tiene el control: el primero que manda sticks (pasa a otro
// cuando ese se desconecta).
#pragma once
#include <stdint.h>

#include "common/protocol.h"

struct WebRc {
  uint16_t throttle;          // 0..RC_THROTTLE_MAX
  int16_t roll, pitch, yaw;   // -RC_STICK_MAX..RC_STICK_MAX
  uint8_t flags;              // RC_FLAG_*
  uint32_t rx_ms;             // millis() del ultimo mensaje
};

bool web_rc_begin();
// false si la pagina no mando nada en timeout_ms (o nunca se conecto).
bool web_rc_latest(WebRc *out, uint32_t now_ms, uint32_t timeout_ms);
// Telemetria del dron hacia la pagina (se llama a ~10 Hz).
void web_rc_push(const TelemPacket *t, bool telem_ok);
// Diagnostico: conexiones WebSocket y mensajes de sticks recibidos.
void web_rc_stats(uint32_t *connects, uint32_t *msgs, uint32_t *bad);
