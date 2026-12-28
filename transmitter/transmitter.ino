/*
 * Proyecto:     Dron quad 5" — transmisor (radio control)
 * Plataforma:   ESP32-S3 o ESP32 clasico
 * Framework:    Arduino-ESP32 3.3.x (ESP-IDF 5.x)
 * Build:        arduino-cli, FQBN esp32:esp32:esp32s3 (o esp32:esp32:esp32)
 * Pines:        src/tx_config.h
 * Madurez:      E1 prototipo. ESP-NOW en difusion sin cifrar (ver README).
 * Mando:        TX_INPUT en src/tx_config.h. Con TX_INPUT_WEB el ESP32 crea la
 *               red "DRON-MANDO"; conecta el celular y abre http://192.168.4.1
 *
 * Envia los sticks a 100 Hz por ESP-NOW en difusion (sin ACK: para mandos
 * es mejor perder un paquete que recibirlo tarde). El dron se enlaza al
 * primer transmisor valido y responde con telemetria a 10 Hz.
 *
 * Consola (115200): la tecla "r" activa/desactiva las lecturas crudas
 * (para calibrar src/tx_config.h).
 */
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>

#include "src/common/protocol.h"
#include "src/sticks.h"
#include "src/tx_config.h"
#if TX_INPUT == TX_INPUT_WEB
#include "src/web_rc.h"
#endif

static const uint8_t kBroadcast[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

static int32_t g_center_roll, g_center_pitch, g_center_yaw;
static uint16_t g_seq = 0;
static uint32_t g_sent = 0, g_send_err = 0;
static bool g_raw_stream = false;

static portMUX_TYPE g_mux = portMUX_INITIALIZER_UNLOCKED;
static TelemPacket g_telem = {};
static uint32_t g_telem_ms = 0;
static bool g_has_telem = false;

static void on_recv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  (void)info;
  if (!link_valid(data, (size_t)len, sizeof(TelemPacket), PKT_TELEM)) return;
  portENTER_CRITICAL(&g_mux);
  memcpy(&g_telem, data, sizeof(g_telem));
  g_telem_ms = millis();
  g_has_telem = true;
  portEXIT_CRITICAL(&g_mux);
}

static int32_t read_avg(int pin, int n) {
  int32_t sum = 0;
  for (int i = 0; i < n; i++) sum += analogRead(pin);
  return sum / n;
}

static bool link_begin() {
#if TX_INPUT == TX_INPUT_WEB
  // Punto de acceso para el celular en el MISMO canal que ESP-NOW: la radio
  // es una sola y no puede estar en dos canales a la vez.
  WiFi.mode(WIFI_AP);
  if (!WiFi.softAP(TX_AP_SSID, TX_AP_PASS, LINK_WIFI_CHANNEL, 0, 2)) return false;
  const wifi_interface_t ifidx = WIFI_IF_AP;
#else
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  (void)esp_wifi_set_ps(WIFI_PS_NONE);  // si falla solo sube la latencia
  if (esp_wifi_set_channel(LINK_WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE) != ESP_OK) return false;
  const wifi_interface_t ifidx = WIFI_IF_STA;
#endif
  if (esp_now_init() != ESP_OK) return false;
  if (esp_now_register_recv_cb(on_recv) != ESP_OK) return false;
  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, kBroadcast, 6);
  peer.channel = LINK_WIFI_CHANNEL;
  peer.ifidx = ifidx;
  peer.encrypt = false;
  return esp_now_add_peer(&peer) == ESP_OK;
}

// Llena los sticks. false = no hay mando valido: no se envia nada y el dron,
// si estaba volando, entra en failsafe (se nivela y baja).
static bool read_input(RcPacket *p) {
#if TX_INPUT == TX_INPUT_WEB
  WebRc w;
  if (!web_rc_latest(&w, millis(), TX_WEB_TIMEOUT_MS)) return false;
  p->throttle = w.throttle;
  p->roll = w.roll;
  p->pitch = w.pitch;
  p->yaw = w.yaw;
  p->flags = w.flags;
#else
  p->throttle = tx_map_throttle(analogRead(PIN_THROTTLE), THR_RAW_MIN, THR_RAW_MAX, INVERT_THROTTLE);
  p->roll = tx_map_stick(analogRead(PIN_ROLL), g_center_roll, STICK_RAW_SPAN, INVERT_ROLL);
  p->pitch = tx_map_stick(analogRead(PIN_PITCH), g_center_pitch, STICK_RAW_SPAN, INVERT_PITCH);
  p->yaw = tx_map_stick(analogRead(PIN_YAW), g_center_yaw, STICK_RAW_SPAN, INVERT_YAW);
  // Interruptores a GND con pull-up: LOW = activado.
  if (digitalRead(PIN_SW_ARM) == LOW) p->flags |= RC_FLAG_ARM;
  if (digitalRead(PIN_SW_MODE) == LOW) p->flags |= RC_FLAG_ANGLE;
#endif
  return true;
}

static void send_rc() {
  RcPacket p = {};
  p.type = PKT_RC;
  p.ver = LINK_PROTO_VER;
  p.net_id = LINK_NET_ID;
  if (!read_input(&p)) return;
  p.seq = g_seq++;
  link_seal(&p, sizeof(p));
  if (esp_now_send(kBroadcast, (const uint8_t *)&p, sizeof(p)) == ESP_OK) {
    g_sent++;
  } else {
    g_send_err++;
  }
}

static const char *state_name(uint8_t s) {
  switch (s) {
    case 0: return "DESARMADO";
    case 1: return "ARMADO";
    case 2: return "FAILSAFE";
  }
  return "?";
}

static void report_and_alarm(uint32_t now) {
  static uint32_t last_print = 0;
  TelemPacket t;
  uint32_t t_ms;
  bool has;
  portENTER_CRITICAL(&g_mux);
  t = g_telem;
  t_ms = g_telem_ms;
  has = g_has_telem;
  portEXIT_CRITICAL(&g_mux);

  const bool lost = !has || (uint32_t)(now - t_ms) > TELEM_LOST_MS;
  const float cell = has ? t.vbat_mv / 1000.0f / TX_BATT_CELLS : 0.0f;
  const bool armed = has && !lost && t.state == 1;
  const bool low_batt = has && !lost && cell > 2.0f && cell < TX_WARN_CELL_V;

  // LED: fijo = armado, parpadeo lento = enlazado desarmado, rapido = sin enlace.
  digitalWrite(PIN_LED, armed ? HIGH : (lost ? (now / 100) % 2 : (now / 500) % 2));
  // Zumbador: sin enlace con el dron armado antes, o bateria baja.
  const bool was_armed = has && t.state != 0;
  digitalWrite(PIN_BUZZER, ((lost && was_armed) || low_batt) ? (now / 250) % 2 : LOW);

#if TX_INPUT == TX_INPUT_WEB
  static uint32_t last_push = 0;
  if (now - last_push >= 100) {
    last_push = now;
    web_rc_push(&t, has && !lost);
  }
#endif

  if (g_raw_stream && now - last_print >= 100) {
    last_print = now;
    Serial.printf("raw thr %4d  roll %4d  pitch %4d  yaw %4d  arm %d  modo %d\n",
                  analogRead(PIN_THROTTLE), analogRead(PIN_ROLL), analogRead(PIN_PITCH),
                  analogRead(PIN_YAW), digitalRead(PIN_SW_ARM) == LOW, digitalRead(PIN_SW_MODE) == LOW);
  } else if (!g_raw_stream && now - last_print >= 500) {
    last_print = now;
    if (lost) {
#if TX_INPUT == TX_INPUT_WEB
      uint32_t conn, msgs, bad;
      web_rc_stats(&conn, &msgs, &bad);
      Serial.printf("sin telemetria del dron | celulares %u, web: conexiones %lu mensajes %lu malos %lu | "
                    "ESP-NOW enviados %lu errores %lu\n",
                    WiFi.softAPgetStationNum(), (unsigned long)conn, (unsigned long)msgs,
                    (unsigned long)bad, (unsigned long)g_sent, (unsigned long)g_send_err);
#else
      Serial.println("sin telemetria del dron");
#endif
    } else {
      Serial.printf("%s | bloqueo %u | %.2f V | roll %.1f pitch %.1f | enlace %u%% | lazo %u us\n",
                    state_name(t.state), t.arm_block, t.vbat_mv / 1000.0f,
                    t.roll_cdeg / 100.0f, t.pitch_cdeg / 100.0f, t.link_quality, t.loop_us_max);
    }
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_SW_ARM, INPUT_PULLUP);
  pinMode(PIN_SW_MODE, INPUT_PULLUP);
  pinMode(PIN_LED, OUTPUT);
  pinMode(PIN_BUZZER, OUTPUT);
  analogReadResolution(12);
  delay(300);

  Serial.println("\n=== Transmisor del dron ===");
#if TX_INPUT == TX_INPUT_STICKS
  Serial.println("Calibrando centros: suelta los sticks de roll, pitch y yaw...");
  g_center_roll = read_avg(PIN_ROLL, 64);
  g_center_pitch = read_avg(PIN_PITCH, 64);
  g_center_yaw = read_avg(PIN_YAW, 64);
  Serial.printf("centros: roll %ld pitch %ld yaw %ld\n", (long)g_center_roll,
                (long)g_center_pitch, (long)g_center_yaw);
  if (digitalRead(PIN_SW_ARM) == LOW) {
    Serial.println("AVISO: interruptor de armado en ON. El dron exige bajarlo y subirlo para armar.");
  }
#endif

  if (!link_begin()) Serial.println("ERROR iniciando ESP-NOW");
#if TX_INPUT == TX_INPUT_WEB
  if (!web_rc_begin()) Serial.println("ERROR iniciando el servidor web");
  Serial.printf("Mando web: conecta el celular a la red \"%s\" (clave \"%s\") y abre http://%s\n",
                TX_AP_SSID, TX_AP_PASS, WiFi.softAPIP().toString().c_str());
#endif
#if TX_INPUT == TX_INPUT_WEB
  const String mac = WiFi.softAPmacAddress();  // ESP-NOW sale por la interfaz AP
#else
  const String mac = WiFi.macAddress();
#endif
  Serial.printf("MAC del transmisor: %s  canal %d\n", mac.c_str(), LINK_WIFI_CHANNEL);
}

void loop() {
  static uint32_t next_us = micros();
  const uint32_t period_us = 1000000u / TX_RATE_HZ;

  if ((int32_t)(micros() - next_us) >= 0) {
    next_us += period_us;
    send_rc();
    report_and_alarm(millis());
  }

  while (Serial.available()) {
    const char c = (char)Serial.read();
    if (c == 'r') {
      g_raw_stream = !g_raw_stream;
    }
  }
  delay(1);
}
