// Conversion de los 14 bytes que entrega el ICM-42688-P (TEMP_DATA1 ..
// GYRO_DATA_Z0, big-endian) a unidades fisicas en ejes del cuerpo (FRD).
// Portable: la usan el driver SPI real, el modo HIL (bytes que llegan del
// simulador) y las pruebas en el PC. Asi el simulador tiene que producir
// exactamente los mismos bytes que el chip.
#pragma once
#include <stdint.h>

#include "../config.h"

struct ImuSample {
  float gyro_dps[3];  // ejes del cuerpo (FRD)
  float accel_g[3];
  float temp_c;
};

static constexpr int kIcmBurstLen = 14;          // temp(2) + accel(6) + gyro(6)
static constexpr float kIcmGyroLsbPerDps = 16.4f;  // +-2000 dps
static constexpr float kIcmAccelLsbPerG = 4096.0f; // +-8 g
static constexpr float kIcmTempLsbPerC = 132.48f;  // T = raw / 132.48 + 25

static inline int16_t icm_be16(const uint8_t *p) { return (int16_t)((p[0] << 8) | p[1]); }

// Devuelve false si el chip marca el dato como no valido (-32768).
static inline bool icm42688_decode(const uint8_t b[kIcmBurstLen], ImuSample *out) {
  static const int kAxisMap[3] = IMU_AXIS_MAP;
  static const int kAxisSign[3] = IMU_AXIS_SIGN;
  if (icm_be16(&b[8]) == -32768 && icm_be16(&b[10]) == -32768) return false;

  float acc_chip[3], gyr_chip[3];
  for (int i = 0; i < 3; i++) {
    acc_chip[i] = icm_be16(&b[2 + 2 * i]) / kIcmAccelLsbPerG;
    gyr_chip[i] = icm_be16(&b[8 + 2 * i]) / kIcmGyroLsbPerDps;
  }
  for (int i = 0; i < 3; i++) {
    out->accel_g[i] = kAxisSign[i] * acc_chip[kAxisMap[i]];
    out->gyro_dps[i] = kAxisSign[i] * gyr_chip[kAxisMap[i]];
  }
  out->temp_c = icm_be16(&b[0]) / kIcmTempLsbPerC + 25.0f;
  return true;
}
