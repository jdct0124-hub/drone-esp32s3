// Unico lugar con numeros de pin. Placa: ESP32-S3-DevKitC-1 (N8 / N16R8).
//
// Pines evitados a proposito en el S3:
//   GPIO0, 3, 45, 46  -> strapping (afectan el arranque)
//   GPIO19, 20        -> USB nativo (consola)
//   GPIO26..32        -> flash SPI;  GPIO33..37 -> PSRAM octal en modulos R8
//   GPIO48 / 38       -> LED RGB de la devkit: NO se usa porque el driver del
//                        LED ocupa un canal RMT y el S3 solo tiene 4 de
//                        transmision, los 4 van a los motores (DShot).
#pragma once

// IMU ICM-42688-P por SPI (bus FSPI del S3)
#define PIN_IMU_SCK   12
#define PIN_IMU_MISO  13
#define PIN_IMU_MOSI  11
#define PIN_IMU_CS    10
#define PIN_IMU_INT1  14   // data-ready: marca el ritmo del lazo de 1 kHz

// Motores (senal DShot al ESC). Orden Betaflight, ver control/mixer.h.
#define PIN_MOTOR1    4    // trasero derecho
#define PIN_MOTOR2    5    // delantero derecho
#define PIN_MOTOR3    6    // trasero izquierdo
#define PIN_MOTOR4    7    // delantero izquierdo

// Bateria por divisor resistivo. Debe ser un canal del ADC1 (GPIO1..10):
// el ADC2 no se puede usar con Wi-Fi/ESP-NOW activo.
#define PIN_VBAT      1

// Opcionales: zumbador activo (via transistor) y LED de estado externo.
#define PIN_BUZZER    15
#define PIN_LED       16

// Reservados para la fase 2 (barometro / brujula por I2C).
#define PIN_I2C_SDA   8
#define PIN_I2C_SCL   9
