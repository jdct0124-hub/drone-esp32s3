// Parametros de vuelo. Los valores de PID son un punto de partida
// conservador para un 5" con 4S; hay que ajustarlos en vuelo (ver README).
#pragma once

// ---------------- Lazo de control ----------------
#define LOOP_HZ              1000      // lo marca el data-ready del IMU
#define IMU_TIMEOUT_MS       20        // sin muestras del IMU -> falla, motores fuera

// ---------------- Orientacion del IMU ----------------
// cuerpo[i] = IMU_AXIS_SIGN[i] * chip[IMU_AXIS_MAP[i]]   (cuerpo en FRD)
// Por defecto: chip plano, cara arriba, flecha X del chip hacia la nariz.
// El chip usa ejes x adelante, y izquierda, z arriba -> y, z cambian de signo.
// VERIFICA con el comando "imu" de la consola antes de poner helices.
#define IMU_AXIS_MAP         {0, 1, 2}
#define IMU_AXIS_SIGN        {1, -1, -1}

// ---------------- Filtros ----------------
#define GYRO_LPF_HZ          90.0f
#define DTERM_LPF_HZ         70.0f
#define GYRO_NOTCH_HZ        0.0f      // 0 = desactivado. Pon la frecuencia del pico
#define GYRO_NOTCH_Q         2.0f      //   de vibracion que veas en el log.
#define RC_SMOOTH_HZ         25.0f     // suaviza el mando (llega a 100 Hz)

// ---------------- Estimador de actitud (Mahony) ----------------
#define MAHONY_KP            0.5f
#define MAHONY_KI            0.02f
#define MAHONY_KP_BOOT       5.0f      // converge rapido los primeros segundos
#define MAHONY_BOOT_MS       2000

// ---------------- Rates (lo que piden los sticks) ----------------
#define RATE_ROLL_DPS        600.0f
#define RATE_PITCH_DPS       600.0f
#define RATE_YAW_DPS         400.0f
#define RATE_EXPO_RP         0.30f
#define RATE_EXPO_YAW        0.20f
#define STICK_DEADBAND       0.02f

// ---------------- Modo angulo (lazo externo) ----------------
#define ANGLE_MAX_DEG        45.0f
#define ANGLE_KP             4.0f      // grados/s de consigna por grado de error
#define ANGLE_MAX_RATE_DPS   300.0f

// ---------------- PID de velocidad angular ----------------
// Salida en unidades de mezcla (1.0 = todo el rango del motor).
//                           kp        ki       kd         kff   i_lim  out_lim
#define PID_ROLL           { 0.0010f,  0.012f,  0.000012f, 0.0f, 0.25f, 0.50f }
#define PID_PITCH          { 0.0011f,  0.013f,  0.000013f, 0.0f, 0.25f, 0.50f }
#define PID_YAW            { 0.0015f,  0.015f,  0.0f,      0.0f, 0.20f, 0.30f }

// TPA: menos P y D con throttle alto (evita oscilaciones a fondo).
#define TPA_BREAKPOINT       0.50f
#define TPA_RATE             0.30f

// ---------------- Motores ----------------
#define DSHOT_KBPS           600       // 600 o 300 (DShot600 / DShot300)
#define MOTOR_IDLE           0.055f    // giro minimo armado
#define AIRMODE_ACTIVATE_THR 0.25f     // airmode solo tras despegar
#define THROTTLE_LOW         0.05f     // por debajo, en tierra: sin PID ni I
#define MOTOR_TEST_MAX       0.15f     // tope de la prueba de motores por consola

// ---------------- Armado y failsafe ----------------
#define ARM_MAX_THROTTLE     0.05f
#define ARM_MAX_TILT_DEG     25.0f
#define LINK_TIMEOUT_MS      250       // sin paquetes validos -> failsafe
#define FAILSAFE_THROTTLE    0.30f     // AJUSTAR: algo menos que el hover
#define FAILSAFE_LAND_MS     5000      // SIN barometro: despues, motores fuera
#define FAILSAFE_DESCENT_MPS 0.8f      // CON barometro: baja a esta velocidad hasta aterrizar
#define FAILSAFE_MAX_MS      120000    // CON barometro: tope de seguridad

// ---------------- Mantener altura (barometro MS5611 por I2C) ----------------
// Modo altura (interruptor ALTURA del mando): el throttle vuelve al centro y
// el centro significa "quedarse a esta altura"; arriba/abajo = subir/bajar.
#define BARO_ENABLED         1         // 0 = sin barometro (el modo altura no arma)
#define BARO_I2C_ADDR        0x77      // 0x76 si el pin CSB del modulo va a VCC
#define BARO_TIMEOUT_MS      500       // sin muestras nuevas -> barometro caido
#define ALT_EST_TAU_S        1.0f      // estimador: menos = sigue mas al barometro (y a su ruido)
#define ALT_STICK_DEADBAND   0.10f     // alrededor del centro del throttle
#define ALT_MAX_CLIMB_MPS    2.0f
#define ALT_MAX_DESCENT_MPS  1.5f
#define ALT_KP               1.2f      // (m/s) por metro de error de altura
#define ALT_VEL_KP           0.12f     // throttle por (m/s) de error de velocidad
#define ALT_VEL_KI           0.10f
#define ALT_I_LIMIT          0.30f
#define ALT_HOVER_THROTTLE   0.35f     // AJUSTAR: throttle que sostiene el dron (el I corrige)
#define ALT_LAND_DETECT_MS   1000

// ---------------- Bateria ----------------
#define BATT_CELLS           4
#define BATT_DIVIDER         11.0f     // (R1 + R2) / R2 ; ej. 100k / 10k
#define BATT_CAL             1.00f     // ajuste fino con un multimetro
#define BATT_ARM_MIN_CELL_V  3.50f
#define BATT_WARN_CELL_V     3.50f
#define BATT_CRIT_CELL_V     3.30f
#define BATT_REQUIRED        1         // 0 = permite armar sin bateria medida (banco USB)

// ---------------- Telemetria ----------------
#define TELEM_HZ             10

// ---------------- Simulacion (HIL: hardware-in-the-loop) ----------------
// 1 = el ESP32-S3 NO usa el IMU ni los motores: recibe por USB los bytes
// del IMU que genera el simulador del PC (simulator/) y le devuelve las
// tramas DShot. El resto (control, armado, ESP-NOW, consola) es el mismo
// codigo que vuela. Compila con HIL_MODE 0 antes de montar el dron real.
#ifndef HIL_MODE
#define HIL_MODE             0
#endif
#define HIL_BAUD             921600    // puerto UART; el USB nativo ignora el baudrate
#define HIL_IMU_TIMEOUT_MS   300       // el PC puede tener pausas; el chip real no
#define HIL_DEBUG_DIV        4         // envia el estado interno 1 de cada 4 lazos (250 Hz)
