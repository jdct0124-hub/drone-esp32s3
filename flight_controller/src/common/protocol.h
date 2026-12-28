// Protocolo ESP-NOW entre transmisor y controlador de vuelo.
// IMPORTANTE: este archivo debe ser IDENTICO en flight_controller/src/common y
// transmitter/src/common (tests/host/run_tests.sh lo comprueba).
#ifndef DRONE_LINK_PROTOCOL_H
#define DRONE_LINK_PROTOCOL_H
#include <stddef.h>
#include <stdint.h>

// Cambia LINK_NET_ID (igual en ambos lados) para que tu dron ignore otros
// transmisores que usen este mismo codigo. No es cifrado: es una etiqueta.
#define LINK_NET_ID        0x5A17C0DEu
#define LINK_WIFI_CHANNEL  1
#define LINK_PROTO_VER     2   // 2: modo altura y altura en la telemetria

enum : uint8_t { PKT_RC = 0xA1, PKT_TELEM = 0xB2 };

enum : uint8_t {
  RC_FLAG_ARM   = 1u << 0,  // interruptor de armado
  RC_FLAG_ANGLE = 1u << 1,  // 1 = modo angulo (auto-nivelado), 0 = acro
  RC_FLAG_ALT   = 1u << 2,  // 1 = mantener altura (el centro del throttle = quieto)
};

#define RC_STICK_MAX    500   // roll/pitch/yaw en [-500, 500]
#define RC_THROTTLE_MAX 1000  // throttle en [0, 1000]

typedef struct __attribute__((packed)) {
  uint8_t  type;       // PKT_RC
  uint8_t  ver;        // LINK_PROTO_VER
  uint32_t net_id;     // LINK_NET_ID
  uint16_t seq;
  uint16_t throttle;
  int16_t  roll;
  int16_t  pitch;
  int16_t  yaw;
  uint8_t  flags;
  uint16_t crc;        // CRC16 de todos los bytes anteriores
} RcPacket;

typedef struct __attribute__((packed)) {
  uint8_t  type;       // PKT_TELEM
  uint8_t  ver;
  uint32_t net_id;
  uint16_t seq;
  uint16_t vbat_mv;
  int16_t  roll_cdeg;  // centesimas de grado
  int16_t  pitch_cdeg;
  int16_t  yaw_cdeg;
  uint8_t  state;      // FlightState
  uint8_t  arm_block;  // ArmBlock (por que no arma)
  uint16_t loop_us_max;
  uint8_t  link_quality;  // % de paquetes RC recibidos en el ultimo segundo
  int16_t  alt_dm;        // altura estimada sobre el despegue, en decimetros
  uint16_t crc;
} TelemPacket;

// CRC16-CCITT (poly 0x1021, init 0xFFFF).
static inline uint16_t link_crc16(const uint8_t *data, size_t len) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; i++) {
    crc ^= (uint16_t)data[i] << 8;
    for (int b = 0; b < 8; b++) {
      crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
    }
  }
  return crc;
}

// El CRC siempre son los 2 ultimos bytes del paquete.
static inline void link_seal(void *pkt, size_t size) {
  uint8_t *p = (uint8_t *)pkt;
  const uint16_t crc = link_crc16(p, size - 2);
  p[size - 2] = (uint8_t)(crc & 0xFF);
  p[size - 1] = (uint8_t)(crc >> 8);
}

static inline bool link_valid(const void *pkt, size_t len, size_t expected, uint8_t type) {
  if (len != expected) return false;
  const uint8_t *p = (const uint8_t *)pkt;
  if (p[0] != type || p[1] != LINK_PROTO_VER) return false;
  uint32_t net;
  __builtin_memcpy(&net, p + 2, sizeof(net));
  if (net != LINK_NET_ID) return false;
  const uint16_t crc = (uint16_t)(p[len - 2] | (p[len - 1] << 8));
  return crc == link_crc16(p, len - 2);
}

#endif  // DRONE_LINK_PROTOCOL_H
