// Pines y calibracion del transmisor. Sirve un ESP32-S3 o un ESP32 clasico.
// Joysticks analogicos de 2 ejes (alimentados a 3.3 V, NUNCA a 5 V: el ADC
// del ESP32 no tolera mas de 3.3 V) + 2 interruptores a GND.
#pragma once

#if defined(CONFIG_IDF_TARGET_ESP32S3)
// Canales del ADC1 (el ADC2 no funciona con Wi-Fi/ESP-NOW activo).
#define PIN_THROTTLE   1
#define PIN_YAW        2
#define PIN_PITCH      3
#define PIN_ROLL       4
#define PIN_SW_ARM     5
#define PIN_SW_MODE    6
#define PIN_LED        7
#define PIN_BUZZER     15
#elif defined(CONFIG_IDF_TARGET_ESP32)
#define PIN_THROTTLE   32
#define PIN_YAW        33
#define PIN_PITCH      34   // 34/35 son solo entrada: perfectos para el ADC
#define PIN_ROLL       35
#define PIN_SW_ARM     25
#define PIN_SW_MODE    26
#define PIN_LED        2
#define PIN_BUZZER     27
#else
#error "Define los pines para esta variante de ESP32"
#endif

// Lecturas crudas (0..4095) del throttle en sus topes. Mide las tuyas con
// la tecla "r" en la consola y ajusta aqui.
#define THR_RAW_MIN    150
#define THR_RAW_MAX    3950

// Recorrido util de roll/pitch/yaw desde el centro (lecturas crudas).
#define STICK_RAW_SPAN 1900

// Invierte el eje si al moverlo el valor va al reves.
// Convencion: roll derecha = +, pitch hacia ATRAS (nariz arriba) = +,
// yaw derecha = +, throttle arriba = +.
#define INVERT_THROTTLE false
#define INVERT_ROLL     false
#define INVERT_PITCH    false
#define INVERT_YAW      false

#define TX_RATE_HZ      100
#define TELEM_LOST_MS   1000   // sin telemetria -> alarma
#define TX_WARN_CELL_V  3.50f
#define TX_BATT_CELLS   4

// ---------------- Fuente del mando ----------------
// TX_INPUT_WEB:    el ESP32 crea su propia red Wi-Fi y sirve una pagina con
//                  sticks tactiles (conecta el celular y abre 192.168.4.1).
// TX_INPUT_STICKS: joysticks analogicos e interruptores en los pines de arriba.
#define TX_INPUT_STICKS 0
#define TX_INPUT_WEB    1
#ifndef TX_INPUT
#define TX_INPUT        TX_INPUT_WEB
#endif

// Red del mando web. Cambia la clave (minimo 8 caracteres).
#define TX_AP_SSID      "DRON-MANDO"
#define TX_AP_PASS      "dron1234"
// Si la pagina deja de mandar datos este tiempo (pantalla bloqueada, celular
// lejos), se dejan de enviar mandos y el dron entra en failsafe.
#define TX_WEB_TIMEOUT_MS 300
