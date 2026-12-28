#include "mahony.h"

#include <math.h>

// Solo se corrige con el acelerometro cuando mide ~1 g: con aceleraciones
// fuertes (maniobras, empuje) no apunta a la vertical y empeoraria la estimacion.
static const float kAccMinG = 0.80f;
static const float kAccMaxG = 1.20f;
static const float kIntegralLimit = 0.1f;  // rad/s

static void normalize_quat(Mahony *m) {
  const float n = sqrtf(m->q0 * m->q0 + m->q1 * m->q1 + m->q2 * m->q2 + m->q3 * m->q3);
  if (n < 1e-6f) {
    m->q0 = 1.0f;
    m->q1 = m->q2 = m->q3 = 0.0f;
    return;
  }
  const float inv = 1.0f / n;
  m->q0 *= inv;
  m->q1 *= inv;
  m->q2 *= inv;
  m->q3 *= inv;
}

static float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

void mahony_init(Mahony *m, float kp, float ki) {
  m->q0 = 1.0f;
  m->q1 = m->q2 = m->q3 = 0.0f;
  m->ix = m->iy = m->iz = 0.0f;
  m->kp = kp;
  m->ki = ki;
}

void mahony_init_from_accel(Mahony *m, float ax, float ay, float az) {
  // Direccion "abajo" medida = -fuerza especifica.
  const float dx = -ax, dy = -ay, dz = -az;
  const float roll = atan2f(dy, dz);
  const float pitch = atan2f(-dx, sqrtf(dy * dy + dz * dz));
  const float cr = cosf(roll * 0.5f), sr = sinf(roll * 0.5f);
  const float cp = cosf(pitch * 0.5f), sp = sinf(pitch * 0.5f);
  m->q0 = cr * cp;
  m->q1 = sr * cp;
  m->q2 = cr * sp;
  m->q3 = -sr * sp;
  normalize_quat(m);
  m->ix = m->iy = m->iz = 0.0f;
}

void mahony_update(Mahony *m, float gx, float gy, float gz,
                   float ax, float ay, float az, float dt) {
  float dx = -ax, dy = -ay, dz = -az;
  const float norm = sqrtf(dx * dx + dy * dy + dz * dz);

  if (norm > kAccMinG && norm < kAccMaxG) {
    const float inv = 1.0f / norm;
    dx *= inv;
    dy *= inv;
    dz *= inv;

    // Gravedad estimada en ejes del cuerpo: R^T * (0, 0, 1).
    const float q0 = m->q0, q1 = m->q1, q2 = m->q2, q3 = m->q3;
    const float vx = 2.0f * (q1 * q3 - q0 * q2);
    const float vy = 2.0f * (q0 * q1 + q2 * q3);
    const float vz = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3;

    // Error = medida x estimada.
    const float ex = dy * vz - dz * vy;
    const float ey = dz * vx - dx * vz;
    const float ez = dx * vy - dy * vx;

    if (m->ki > 0.0f) {
      m->ix = clampf(m->ix + m->ki * ex * dt, -kIntegralLimit, kIntegralLimit);
      m->iy = clampf(m->iy + m->ki * ey * dt, -kIntegralLimit, kIntegralLimit);
      m->iz = clampf(m->iz + m->ki * ez * dt, -kIntegralLimit, kIntegralLimit);
    }
    gx += m->kp * ex + m->ix;
    gy += m->kp * ey + m->iy;
    gz += m->kp * ez + m->iz;
  }

  // q_dot = 0.5 * q (x) (0, w)
  const float q0 = m->q0, q1 = m->q1, q2 = m->q2, q3 = m->q3;
  const float h = 0.5f * dt;
  m->q0 = q0 + h * (-q1 * gx - q2 * gy - q3 * gz);
  m->q1 = q1 + h * (q0 * gx + q2 * gz - q3 * gy);
  m->q2 = q2 + h * (q0 * gy - q1 * gz + q3 * gx);
  m->q3 = q3 + h * (q0 * gz + q1 * gy - q2 * gx);
  normalize_quat(m);
}

void mahony_euler(const Mahony *m, float *roll, float *pitch, float *yaw) {
  const float q0 = m->q0, q1 = m->q1, q2 = m->q2, q3 = m->q3;
  *roll = atan2f(2.0f * (q0 * q1 + q2 * q3), 1.0f - 2.0f * (q1 * q1 + q2 * q2));
  *pitch = asinf(clampf(2.0f * (q0 * q2 - q3 * q1), -1.0f, 1.0f));
  *yaw = atan2f(2.0f * (q0 * q3 + q1 * q2), 1.0f - 2.0f * (q2 * q2 + q3 * q3));
}

float mahony_tilt(const Mahony *m) {
  // Angulo entre el eje z del cuerpo y la vertical: cos = R(2,2).
  const float c = m->q0 * m->q0 - m->q1 * m->q1 - m->q2 * m->q2 + m->q3 * m->q3;
  return acosf(clampf(c, -1.0f, 1.0f));
}
