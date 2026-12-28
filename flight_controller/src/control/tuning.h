// Comando de consola "pid" para ajustar el controlador en marcha.
// Portable: lo usan la consola del dron y el SITL del PC.
//
//   pid                          -> muestra los valores actuales
//   pid roll  <kp> <ki> <kd> [kff]
//   pid pitch <kp> <ki> <kd> [kff]
//   pid yaw   <kp> <ki> <kd> [kff]
//   pid angle <kp>               -> P del modo angulo
//   pid alt <kp> <vel_kp> <vel_ki> -> modo altura (posicion y velocidad vertical)
//
// Los cambios viven en RAM: al reiniciar vuelven los de config.h.
#pragma once
#include <stddef.h>

#include "pid.h"

enum class TuneKind { SHOW, SET_AXIS, SET_ANGLE, SET_ALT };

// Ganancias del modo altura que se pueden ajustar en marcha.
struct AltGains {
  float kp, vel_kp, vel_ki;
};

// Todo lo ajustable, junto: lo comparten la consola, el SITL y las pruebas.
struct TuneState {
  PidGains axis[3];
  float angle_kp;
  AltGains alt;
};

struct TuneCmd {
  TuneKind kind;
  int axis;        // 0 roll, 1 pitch, 2 yaw (SET_AXIS)
  float kp, ki, kd, kff;
  bool has_kff;    // si no viene, se conserva el kff actual
};

// Topes de seguridad: un error de tipeo (1 en vez de 0.001) no debe llegar
// a los motores. Son ~10x los valores tipicos de un 5".
#define TUNE_MAX_KP     0.02f
#define TUNE_MAX_KI     0.5f
#define TUNE_MAX_KD     0.001f
#define TUNE_MAX_KFF    0.01f
#define TUNE_MAX_ANGLE  20.0f
#define TUNE_MAX_ALT_KP 5.0f
#define TUNE_MAX_ALT_V  0.5f

// args: el texto despues de "pid" (puede ser NULL o vacio).
// Devuelve false y deja un mensaje en err si el comando no es valido.
bool tune_parse(const char *args, TuneCmd *out, char *err, size_t err_len);

// Aplica cmd sobre las ganancias actuales (conserva i_limit/out_limit).
void tune_apply(const TuneCmd &cmd, TuneState *s);

// Una linea por eje, formato estable que lee el simulador:
//   "pid roll 0.001 0.012 1.2e-05 0"  ...  "pid angle 4"  "pid alt 1.2 0.12 0.1"
size_t tune_format(const TuneState &s, char *buf, size_t len);

extern const char *const kTuneAxisName[3];
