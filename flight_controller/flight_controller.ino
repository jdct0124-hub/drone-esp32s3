/*
 * Proyecto:     Dron quad 5" — controlador de vuelo
 * Plataforma:   ESP32-S3 (DevKitC-1 N8 / N16R8)
 * Framework:    Arduino-ESP32 3.3.x (ESP-IDF 5.x). No compila con el core 2.x.
 * Build:        arduino-cli, FQBN esp32:esp32:esp32s3 (ver README)
 * Dependencias: solo el core (SPI, WiFi, ESP-NOW, RMT)
 * Pines:        src/pins.h      Parametros: src/config.h
 * Supuestos:    A-01 IMU ICM-42688-P por SPI con INT1 cableado.
 *               A-02 ESC con DShot600 (BLHeli_32 / AM32 / BLHeli_S).
 *               A-03 Transmisor = carpeta ../transmitter (ESP-NOW, 100 Hz).
 * Madurez:      E1 prototipo. Falta: barometro (altitud), GPS, ajuste de PID
 *               guardado en NVS, blackbox, deteccion de choque.
 * Verificacion: ver README (nivel alcanzado y pruebas).
 *
 * Arquitectura:
 *   Nucleo 1, prioridad alta : flight_task  (IMU -> Mahony -> PID -> mezcla -> DShot) a 1 kHz
 *   Nucleo 0                 : Wi-Fi / ESP-NOW (recepcion de mandos)
 *   Nucleo 1, prioridad 1    : loop() -> bateria, telemetria, consola, LED, zumbador
 */
#include <WiFi.h>
#include <esp_wifi.h>

#include "src/app/console.h"
#include "src/app/flight_task.h"
#include "src/config.h"
#include "src/drivers/battery.h"
#include "src/hil/hil_link.h"
#include "src/link/rc_link.h"
#include "src/pins.h"

static RcLink g_link;
static Battery g_battery;
static bool g_fc_ok = false;

static void update_indicators(const FlightSnapshot &s, uint32_t now) {
  bool led;
  bool buzz = false;
  const float cell = g_battery.cellVolts();
  const bool batt_crit = g_battery.present() && cell < BATT_CRIT_CELL_V;
  const bool batt_warn = g_battery.present() && cell < BATT_WARN_CELL_V;

  if (!g_fc_ok || s.imu_fault) {
    led = (now / 100) % 2;                      // parpadeo rapido: falla
    buzz = (now / 500) % 2;
  } else if (s.state == FlightState::FAILSAFE) {
    led = (now / 100) % 2;
    buzz = true;
  } else if (s.state == FlightState::ARMED) {
    led = true;
    if (batt_crit) buzz = (now / 200) % 2;
    else if (batt_warn) buzz = (now % 2000) < 100;
  } else {
    led = (now / 500) % 2;                      // parpadeo lento: desarmado
  }
  digitalWrite(PIN_LED, led);
  digitalWrite(PIN_BUZZER, buzz);
}

static void send_telemetry(const FlightSnapshot &s) {
  TelemPacket t = {};
  t.vbat_mv = (uint16_t)(g_battery.volts() * 1000.0f);
  t.roll_cdeg = (int16_t)(s.att.roll_deg * 100.0f);
  t.pitch_cdeg = (int16_t)(s.att.pitch_deg * 100.0f);
  t.yaw_cdeg = (int16_t)(s.att.yaw_deg * 100.0f);
  t.state = (uint8_t)s.state;
  t.arm_block = (uint8_t)s.block;
  t.loop_us_max = s.loop_us_max;
  t.link_quality = g_link.quality();
  t.alt_dm = (int16_t)constrain(s.alt_m * 10.0f, -32000.0f, 32000.0f);
  g_link.sendTelemetry(&t);
}

void setup() {
#if HIL_MODE
  // Entran 1000 muestras del IMU por segundo y salen 1000 tramas DShot.
  Serial.setRxBufferSize(4096);
  Serial.setTxBufferSize(4096);
  Serial.begin(HIL_BAUD);
#else
  Serial.begin(115200);
#endif
  pinMode(PIN_LED, OUTPUT);
  pinMode(PIN_BUZZER, OUTPUT);
  digitalWrite(PIN_BUZZER, LOW);
  delay(500);
  Serial.println("\n=== Dron ESP32-S3 — controlador de vuelo ===");
  Serial.println("ATENCION: quita las helices para cualquier prueba en banco.");
#if HIL_MODE
  Serial.println("MODO HIL: IMU y motores simulados por el PC (simulator/run.py). NO VUELA.");
#endif

  g_battery.begin(PIN_VBAT, BATT_DIVIDER, BATT_CAL, BATT_CELLS);

  if (!g_link.begin()) Serial.println("[link] ERROR iniciando ESP-NOW");
  uint8_t mac[6] = {};
  esp_wifi_get_mac(WIFI_IF_STA, mac);
  Serial.printf("[link] MAC del dron: %02X:%02X:%02X:%02X:%02X:%02X  canal %d\n", mac[0], mac[1],
                mac[2], mac[3], mac[4], mac[5], LINK_WIFI_CHANNEL);

  g_fc_ok = flight_start(&g_link, &g_battery);
  if (!g_fc_ok) Serial.println("[fc] el dron NO podra armar. Revisa el cableado y reinicia.");
  Serial.println("escribe 'help' para ver los comandos");
}

void loop() {
  static uint32_t last_batt = 0, last_telem = 0, last_quality = 0;
  const uint32_t now = millis();

  if (now - last_batt >= 20) {
    last_batt = now;
#if HIL_MODE
    g_battery.updateFromPinMv(hil_vbat_pin_mv());
#else
    g_battery.update();
#endif
  }
  if (now - last_quality >= 1000) {
    last_quality = now;
    g_link.updateQuality();
  }
  const FlightSnapshot snap = flight_snapshot(false);
  if (now - last_telem >= 1000 / TELEM_HZ) {
    last_telem = now;
    send_telemetry(snap);
  }
  update_indicators(snap, now);
  console_poll(g_link, g_battery);
  delay(5);
}
