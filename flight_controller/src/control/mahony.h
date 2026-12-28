// Estimador de actitud (filtro complementario de Mahony en cuaternion).
//
// Convencion de ejes del cuerpo (FRD, la misma de todo el firmware):
//   x = adelante, y = derecha, z = abajo.
//   roll  > 0 : ala derecha abajo
//   pitch > 0 : nariz arriba
//   yaw   > 0 : nariz a la derecha (horario visto desde arriba)
#pragma once

struct Mahony {
  float q0, q1, q2, q3;  // cuaternion cuerpo -> tierra (NED)
  float ix, iy, iz;      // integral del error (sesgo residual del gyro), rad/s
  float kp, ki;
};

void mahony_init(Mahony *m, float kp, float ki);

// Arranca con la actitud que indica el acelerometro (yaw = 0) para no
// esperar a que el filtro converja desde cero.
void mahony_init_from_accel(Mahony *m, float ax, float ay, float az);

// gx..gz: velocidad angular en rad/s. ax..az: acelerometro en g (fuerza
// especifica: en reposo y nivelado mide (0, 0, -1) en FRD). dt en segundos.
void mahony_update(Mahony *m, float gx, float gy, float gz,
                   float ax, float ay, float az, float dt);

// Angulos de Euler (ZYX) en radianes.
void mahony_euler(const Mahony *m, float *roll, float *pitch, float *yaw);

// Inclinacion total respecto a la vertical, en radianes.
float mahony_tilt(const Mahony *m);
