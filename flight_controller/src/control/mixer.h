// Mezclador quad X y curvas de mando.
//
// Orden de motores (igual que Betaflight, "props in" por defecto),
// visto desde arriba con la nariz hacia adelante:
//
//        adelante
//     M4 (CW)   M2 (CCW)
//          \   /
//           [ ]
//          /   \ .
//     M3 (CCW)  M1 (CW)
//
//   M1 trasero derecho, M2 delantero derecho,
//   M3 trasero izquierdo, M4 delantero izquierdo.
#pragma once

struct MixerOutput {
  float motor[4];   // 0..1 (0 = parado, idle..1 armado)
  bool saturated;   // se recorto la mezcla: congelar integradores
};

// throttle 0..1; roll/pitch/yaw en unidades de mezcla (~ -0.5..0.5).
// idle: fraccion minima con el dron armado.
// airmode: mueve el throttle para conservar autoridad de control en los extremos.
MixerOutput mixer_quadx(float throttle, float roll, float pitch, float yaw,
                        float idle, bool airmode);

// Stick -1..1 -> grados/s con expo (0 = lineal, 1 = cubico).
float rc_rate_curve(float stick, float max_dps, float expo);

// Banda muerta alrededor del centro, reescalando el resto a -1..1.
float rc_deadband(float stick, float band);

// Atenuacion de P y D con throttle alto (TPA): 1 hasta breakpoint,
// baja linealmente a (1 - tpa_rate) con throttle = 1.
float tpa_factor(float throttle, float breakpoint, float tpa_rate);
