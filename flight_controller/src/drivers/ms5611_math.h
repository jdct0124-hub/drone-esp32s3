// Barometro MS5611: de las lecturas crudas (D1 presion, D2 temperatura,
// ADC de 24 bits) y los 6 coeficientes de fabrica (PROM) a Pa y grados.
// Formulas del datasheet MS5611-01BA03 (incluida la compensacion de 2.o
// orden) y CRC de la nota AN520. Portable: la usan el driver I2C real, el
// modo HIL y las pruebas. El simulador genera D1/D2 con la inversa exacta.
#pragma once
#include <stdint.h>

// Lo que entrega el chip: PROM (se lee una vez) y el ultimo par D1/D2.
struct BaroRaw {
  uint16_t prom[8];
  uint32_t d1;  // presion cruda
  uint32_t d2;  // temperatura cruda
};

struct BaroSample {
  int32_t pressure_pa;
  int32_t temp_centi;  // centesimas de grado
};

// CRC de 4 bits de la PROM (palabra 7, 4 bits bajos). prom[8] no se modifica.
static inline uint8_t ms5611_crc4(const uint16_t prom_in[8]) {
  uint16_t prom[8];
  for (int i = 0; i < 8; i++) prom[i] = prom_in[i];
  prom[7] &= 0xFF00;
  uint32_t rem = 0;
  for (int cnt = 0; cnt < 16; cnt++) {
    rem ^= (cnt & 1) ? (prom[cnt >> 1] & 0x00FF) : (prom[cnt >> 1] >> 8);
    for (int bit = 8; bit > 0; bit--) rem = (rem & 0x8000) ? (rem << 1) ^ 0x3000 : (rem << 1);
  }
  return (uint8_t)((rem >> 12) & 0x0F);
}

static inline bool ms5611_prom_ok(const uint16_t prom[8]) {
  if (prom[1] == 0 || prom[1] == 0xFFFF) return false;  // chip ausente o bus flotante
  return ms5611_crc4(prom) == (prom[7] & 0x0F);
}

static inline void ms5611_compute(const uint16_t prom[8], uint32_t d1, uint32_t d2, BaroSample *out) {
  const int64_t C1 = prom[1], C2 = prom[2], C3 = prom[3], C4 = prom[4], C5 = prom[5], C6 = prom[6];
  const int64_t dT = (int64_t)d2 - C5 * 256;
  int64_t temp = 2000 + dT * C6 / 8388608;       // 2^23
  int64_t off = C2 * 65536 + C4 * dT / 128;      // 2^16, 2^7
  int64_t sens = C1 * 32768 + C3 * dT / 256;     // 2^15, 2^8
  if (temp < 2000) {
    const int64_t t2 = dT * dT / 2147483648LL;   // 2^31
    const int64_t d = temp - 2000;
    int64_t off2 = 5 * d * d / 2;
    int64_t sens2 = 5 * d * d / 4;
    if (temp < -1500) {
      const int64_t e = temp + 1500;
      off2 += 7 * e * e;
      sens2 += 11 * e * e / 2;
    }
    temp -= t2;
    off -= off2;
    sens -= sens2;
  }
  out->temp_centi = (int32_t)temp;
  out->pressure_pa = (int32_t)(((int64_t)d1 * sens / 2097152 - off) / 32768);  // 2^21, 2^15
}
