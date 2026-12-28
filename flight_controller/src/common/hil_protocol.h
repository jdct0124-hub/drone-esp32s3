// Protocolo del modo HIL (hardware-in-the-loop) por el puerto serie USB.
// Portable: lo usan el firmware (HIL_MODE), el SITL del PC y las pruebas.
// La contraparte en Python esta en simulator/sim/hil_proto.py: si cambias
// algo aqui, cambialo alli (las pruebas comparan ambos).
//
// Trama:  A5 5A | tipo | len | payload[len] | crc16 (LE) de tipo+len+payload
// El CRC es el mismo del enlace de radio (CRC-16/CCITT-FALSE).
// Fuera de las tramas, lo que imprime el dron es texto normal (consola):
// el texto es ASCII y nunca contiene el byte 0xA5.
#pragma once
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "protocol.h"

#define HIL_SYNC0 0xA5
#define HIL_SYNC1 0x5A
#define HIL_MAX_PAYLOAD 96
#define HIL_OVERHEAD 6  // sync(2) + tipo + len + crc(2)

enum : uint8_t {
  // PC -> dron
  HIL_IMU = 0x01,    // muestra del IMU: los mismos bytes que el chip por SPI
  HIL_RC = 0x02,     // mando (solo SITL; el dron real usa ESP-NOW)
  HIL_LINE = 0x03,   // linea de consola ("status", "pid roll ...")
  HIL_BARO = 0x04,   // barometro MS5611: PROM + lecturas crudas D1/D2 (50 Hz)
  // dron -> PC
  HIL_MOTOR = 0x81,  // las 4 tramas DShot de 16 bits, tal cual van al ESC
  HIL_DEBUG = 0x82,  // estado interno del controlador para graficas
};

typedef struct __attribute__((packed)) {
  uint32_t t_us;         // tiempo del simulador (reloj del IMU)
  uint16_t seq;          // se devuelve en HIL_MOTOR (control de flujo)
  uint8_t regs[14];      // TEMP_DATA1..GYRO_DATA_Z0, big-endian, ejes del chip
  uint16_t vbat_pin_mv;  // milivoltios en el pin del divisor de bateria
} HilImu;

typedef struct __attribute__((packed)) {
  uint16_t prom[8];  // coeficientes de fabrica (con su CRC en prom[7])
  uint32_t d1;       // presion cruda (24 bits)
  uint32_t d2;       // temperatura cruda (24 bits)
} HilBaro;

typedef struct __attribute__((packed)) {
  uint16_t throttle;  // igual que RcPacket
  int16_t roll, pitch, yaw;
  uint8_t flags;
} HilRc;

typedef struct __attribute__((packed)) {
  uint16_t seq;       // seq de la muestra HilImu que produjo esta salida
  uint16_t dshot[4];  // tramas completas (11 bits valor + telem + CRC)
} HilMotor;

typedef struct __attribute__((packed)) {
  uint16_t seq;
  uint8_t state;       // FlightState
  uint8_t block;       // ArmBlock
  float att_deg[3];    // actitud estimada (roll, pitch, yaw)
  float rate_sp[3];    // consigna de velocidad (dps)
  float gyro_f[3];     // gyro filtrado (dps)
  float pid[3];        // salida del PID (unidades de mezcla)
  float rc[4];         // throttle, roll, pitch, yaw recibidos
  uint8_t rc_flags;    // RC_FLAG_*
  uint16_t loop_us;    // tiempo de calculo de esta iteracion
  float alt[4];        // altura estimada (m), vel. vertical (m/s), altura objetivo, throttle
  uint8_t alt_flags;   // HIL_ALT_*
} HilDebug;

enum : uint8_t { HIL_ALT_ACTIVE = 1, HIL_ALT_FLYING = 2, HIL_ALT_BARO_OK = 4, HIL_ALT_HOLDING = 8 };

// Arma la trama en out (tamano >= len + HIL_OVERHEAD). Devuelve su largo.
static inline size_t hil_frame(uint8_t type, const void *payload, uint8_t len, uint8_t *out) {
  out[0] = HIL_SYNC0;
  out[1] = HIL_SYNC1;
  out[2] = type;
  out[3] = len;
  if (len) memcpy(&out[4], payload, len);
  const uint16_t crc = link_crc16(&out[2], (size_t)len + 2);
  out[4 + len] = (uint8_t)(crc & 0xFF);
  out[5 + len] = (uint8_t)(crc >> 8);
  return (size_t)len + HIL_OVERHEAD;
}

struct HilParser {
  uint8_t buf[HIL_MAX_PAYLOAD + 4];  // tipo, len, payload, crc
  uint8_t state;
  uint8_t pos;
  uint32_t crc_errors;
};

enum HilParse : int8_t {
  HIL_PARSE_TEXT = -1,  // el byte no pertenece a una trama
  HIL_PARSE_MORE = 0,
  HIL_PARSE_FRAME = 1,  // trama valida: hil_type() / hil_payload()
};

static inline void hil_parser_init(HilParser *p) { memset(p, 0, sizeof(*p)); }
static inline uint8_t hil_type(const HilParser *p) { return p->buf[0]; }
static inline uint8_t hil_len(const HilParser *p) { return p->buf[1]; }
static inline const uint8_t *hil_payload(const HilParser *p) { return &p->buf[2]; }

static inline HilParse hil_parse_byte(HilParser *p, uint8_t b) {
  switch (p->state) {
    case 0:
      if (b == HIL_SYNC0) {
        p->state = 1;
        return HIL_PARSE_MORE;
      }
      return HIL_PARSE_TEXT;
    case 1:
      if (b == HIL_SYNC1) {
        p->state = 2;
        p->pos = 0;
        return HIL_PARSE_MORE;
      }
      p->state = (b == HIL_SYNC0) ? 1 : 0;
      return HIL_PARSE_MORE;
    default: {
      p->buf[p->pos++] = b;
      if (p->pos == 2 && p->buf[1] > HIL_MAX_PAYLOAD) {  // largo imposible: resincroniza
        p->state = 0;
        p->crc_errors++;
        return HIL_PARSE_MORE;
      }
      if (p->pos < 2 || p->pos < (uint8_t)(p->buf[1] + 4)) return HIL_PARSE_MORE;
      p->state = 0;
      const uint8_t len = p->buf[1];
      const uint16_t got = (uint16_t)(p->buf[2 + len] | (p->buf[3 + len] << 8));
      if (got != link_crc16(p->buf, (size_t)len + 2)) {
        p->crc_errors++;
        return HIL_PARSE_MORE;
      }
      return HIL_PARSE_FRAME;
    }
  }
}
