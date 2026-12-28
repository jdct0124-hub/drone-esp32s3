// Modo HIL: el puerto serie hace de IMU y de ESC.
// Una tarea (nucleo 0) separa lo que llega del PC: muestras del IMU (a una
// cola que despierta al lazo de vuelo, como lo haria INT1), lineas de
// consola y el voltaje simulado de la bateria. Solo se compila con HIL_MODE.
#pragma once
#include "../config.h"

#if HIL_MODE
#include <Arduino.h>

#include "../common/hil_protocol.h"
#include "../drivers/icm42688_decode.h"
#include "../drivers/ms5611_math.h"

// Llamar despues de Serial.begin(). Devuelve false si no hay memoria.
bool hil_begin();

// Espera la siguiente muestra del simulador (hace el papel de INT1 + SPI).
// t_us: reloj del simulador. false si no llego nada en timeout_ms.
bool hil_wait_imu(ImuSample *out, uint32_t *t_us, uint32_t timeout_ms);

// values: 0 = parado, 48..2047 = throttle (lo mismo que DshotOutput::write).
// Envia las tramas DShot completas, con su CRC, marcadas con la ultima muestra.
void hil_send_motors(const uint16_t values[4]);

// Estado interno para las graficas del simulador (se completa el seq).
void hil_send_debug(HilDebug *d);

float hil_vbat_pin_mv();
// Ultima lectura del barometro simulado; seq cambia con cada muestra nueva.
bool hil_baro_latest(BaroRaw *out, uint32_t *seq);
bool hil_read_line(char *buf, size_t len);
uint32_t hil_frame_errors();
#endif
