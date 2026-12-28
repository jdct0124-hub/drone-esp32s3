// Altura: estimador (barometro + acelerometro) y modo "mantener altura".
// Portable: se prueba en el PC y corre igual en el ESP32 y en el SITL.
//
// Estimador: filtro complementario de 3.er orden. El acelerometro da la
// respuesta rapida, el barometro corrige la deriva y un tercer estado
// aprende el sesgo del acelerometro vertical. Altura h hacia ARRIBA, en m
// sobre el punto de despegue.
//
// Controlador (stick de throttle con resorte al centro):
//   centro (+-deadband) -> mantener la altura actual
//   arriba / abajo      -> subir / bajar a velocidad proporcional al stick
// Cascada: P de altura -> velocidad vertical -> PI -> throttle (+ hover).
#pragma once
#include <stdint.h>

struct AltConfig {
  float est_tau_s;       // constante de tiempo del estimador
  float deadband;        // stick 0..1: zona muerta alrededor de 0.5
  float max_climb_mps;
  float max_descent_mps;
  float kp;              // (m/s) por metro de error de altura
  float vel_kp;          // throttle por (m/s) de error de velocidad
  float vel_ki;
  float i_limit;
  float hover_throttle;  // punto de partida; el I corrige el resto
  uint32_t land_detect_ms;
};

struct AltEstimator {
  float h;         // m, arriba
  float vz;        // m/s, arriba
  float acc_bias;  // m/s^2
  float baro_h;    // ultima altura medida por el barometro
};

enum class AltState : uint8_t { LANDED = 0, FLYING = 1 };

struct AltHold {
  AltState state;
  float target_h;
  bool holding;        // stick en el centro: se sostiene target_h
  float integ;
  float vz_sp;
  float throttle;
  uint32_t landing_since_ms;
  bool landing_timing;
};

void alt_est_reset(AltEstimator *e, float h);
// az_up: aceleracion vertical hacia arriba sin gravedad (m/s^2).
void alt_est_update(AltEstimator *e, float az_up, float dt, float tau_s);
void alt_est_baro(AltEstimator *e, float h_baro);

// Aceleracion vertical (arriba, m/s^2, sin gravedad) a partir del
// acelerometro (g, cuerpo FRD) y el cuaternion cuerpo -> NED.
float alt_vertical_accel(const float accel_g[3], float q0, float q1, float q2, float q3);

// Altura barometrica (atmosfera estandar), en m.
float alt_from_pressure(float pressure_pa);

// Stick de throttle 0..1 -> velocidad vertical pedida (m/s, arriba +).
float alt_stick_to_climb(float stick, const AltConfig &cfg);

void alt_hold_reset(AltHold *s);
// Entra al modo altura. airborne: ya volando -> sostiene la altura actual
// sin salto de throttle (current_throttle es el que se estaba usando).
void alt_hold_engage(AltHold *s, const AltConfig &cfg, const AltEstimator &e, bool airborne,
                     float current_throttle, float tilt_cos);
// Devuelve el throttle (0 = en tierra). tilt_cos: coseno de la inclinacion.
float alt_hold_step(AltHold *s, const AltConfig &cfg, const AltEstimator &e, float climb_sp,
                    float tilt_cos, float dt, uint32_t now_ms);
