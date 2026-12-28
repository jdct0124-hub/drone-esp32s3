# Dron quad 5" con ESP32-S3 como controlador de vuelo

Firmware propio de controlador de vuelo, más un transmisor hecho con un segundo ESP32 comunicado por ESP-NOW.

```
Drone_ESP32S3/
├── flight_controller/          ← se flashea en el ESP32-S3 del dron
│   ├── flight_controller.ino   ← arranque y tareas de baja prioridad
│   └── src/
│       ├── pins.h, config.h    ← pines y TODOS los parámetros de vuelo
│       ├── control/            ← lógica portable, probada en el PC
│       │   ├── filters         biquad LPF/notch, PT1
│       │   ├── mahony          estimador de actitud (cuaternión)
│       │   ├── pid             PID de velocidad angular (D sobre medida, anti-windup)
│       │   ├── mixer           mezcla quad X con desaturación y airmode, rates, TPA
│       │   ├── arming          máquina de estados de armado y failsafe
│       │   └── flight_core     une todo: (IMU + mando) → 4 motores
│       ├── drivers/            ICM-42688-P (SPI), DShot (RMT), batería (ADC)
│       ├── link/               ESP-NOW: recepción de mandos y telemetría
│       ├── hil/                modo simulación: IMU y ESC por el puerto serie
│       └── app/                tarea de vuelo 1 kHz, consola serie
├── transmitter/                ← se flashea en el ESP32 del radio control
│   └── src/web_rc, web_page    mando web: red Wi-Fi propia + sticks táctiles
├── simulator/                  ← simulador 3D en el PC (Python + Chrome)
│   ├── run.py                  arranque: --sitl o --port COMx
│   ├── sim/                    física, IMU, ESC, protocolo, servidor web
│   ├── sitl/                   el controlador compilado para el PC
│   ├── web/                    vista 3D, gráficas, ajuste de PID
│   └── tests/                  pruebas con pytest
└── tests/host/                 ← pruebas de la lógica del firmware en el PC
```

## Cómo funciona el control

```
IMU 1 kHz ─► sesgo ─► notch ─► LPF 90 Hz ─┬─► Mahony ─► roll/pitch ─┐
                                          │                         ▼
mando ─► suavizado ─► modo ángulo: P(ángulo) ─► consigna de velocidad
                   └► modo acro:  rates+expo ─┘          │
                                                         ▼
                        PID velocidad (TPA, D filtrado, anti-windup)
                                                         ▼
                        mezclador X (desaturación, airmode) ─► DShot600 ×4
```

- **Tareas:** el lazo de vuelo corre en el núcleo 1 con prioridad alta y lo despierta la interrupción *data-ready* del IMU. El Wi-Fi y ESP-NOW van en el núcleo 0. Batería, telemetría, consola y LED corren en `loop()`, en el núcleo 1 con prioridad baja.
- **Modos:** acro (los sticks piden velocidad angular) y ángulo (los sticks piden inclinación, hasta 45°, y el dron se nivela solo).
- **Mantener altura** (botón ALTURA del mando): el throttle vuelve al centro con resorte. Centro = quedarse a esa altura; arriba sube y abajo baja, hasta 2 y 1,5 m/s. Sale del suelo al empujar hacia arriba y detecta el aterrizaje. Usa el barómetro fusionado con el acelerómetro. **No mantiene la posición horizontal**: con viento se desliza, porque eso requiere GPS o flujo óptico.
- **Seguridad:**
  - Armar exige subir el interruptor con el throttle abajo, enlace, IMU calibrado, dron nivelado (< 25°) y batería presente.
  - Si se enciende con el interruptor en ON, no arma hasta bajarlo y volverlo a subir.
  - **Failsafe:** tras 250 ms sin mandos se nivela y baja.
    - **Con barómetro:** baja a 0,8 m/s hasta detectar el suelo y ahí desarma. Tiene un tope de seguridad de 120 s.
    - **Sin barómetro:** baja con `FAILSAFE_THROTTLE` y a los 5 s corta los motores.
  - Si el IMU deja de responder 20 ms, corta los motores hasta reiniciar.
  - Watchdog de 1 s en la tarea de vuelo.
  - En tierra (throttle bajo y sin haber despegado) el PID no actúa ni acumula integral.

## Lista de materiales

| Pieza | Recomendación | Notas |
|---|---|---|
| Chasis | 5" / 250 mm de carbono | |
| Motores ×4 | 2306 ~2400 KV (4S) o 2207 ~1800 KV (6S) | |
| ESC | 4 en 1, 35–45 A, **DShot600** (BLHeli_32, AM32 o BLHeli_S) | debe aceptar DShot |
| Hélices | 5" tripala, varios juegos | |
| Batería | LiPo 4S 1300–1500 mAh con XT60 + cargador balanceador | cargar siempre con balanceo |
| Controlador | ESP32-S3-DevKitC-1 | |
| IMU | Módulo **ICM-42688-P** con SPI e INT expuestos | montarlo sobre espuma o gomas |
| Barómetro | Módulo **MS5611** (GY-63) por I2C | para "mantener altura"; tapar con espuma (el viento de las hélices lo engaña) |
| BEC | 5 V / 2–3 A (muchos ESC 4 en 1 traen uno) | alimenta el ESP32 por el pin 5V |
| Divisor de batería | 100 kΩ + 10 kΩ, 1 % | 16,8 V → 1,53 V en el pin |
| Condensador | 470–1000 µF, 35 V, low-ESR, en la entrada del ESC | absorbe picos que resetean el ESP32 |
| Zumbador y LED | Zumbador activo 5 V con transistor NPN, LED con 330 Ω | opcionales |
| Transmisor | ESP32 (S3 o clásico) + 2 joysticks analógicos + 2 interruptores + LED/zumbador | joysticks a **3,3 V**, nunca a 5 V |

## Conexiones del dron (ESP32-S3)

| Señal | GPIO | Hacia |
|---|---|---|
| SPI SCK / MISO / MOSI / CS | 12 / 13 / 11 / 10 | ICM-42688-P SCL / SDO / SDA / CS |
| IMU INT1 | 14 | ICM-42688-P INT1 |
| Motor 1 (trasero derecho) | 4 | ESC M1 |
| Motor 2 (delantero derecho) | 5 | ESC M2 |
| Motor 3 (trasero izquierdo) | 6 | ESC M3 |
| Motor 4 (delantero izquierdo) | 7 | ESC M4 |
| Batería (divisor) | 1 | punto medio del divisor 100k/10k |
| Zumbador / LED | 15 / 16 | transistor / LED |
| I2C SDA / SCL | 8 / 9 | MS5611 SDA / SCL (dirección 0x77; 0x76 si CSB va a VCC) |
| IMU VCC | 3V3 | **no** a 5 V |
| GND | GND | común con el ESC y el IMU |

Los 4 canales RMT de transmisión del S3 se usan todos en DShot, así que **el LED RGB de la devkit no puede usarse**, porque su driver ocupa otro canal RMT.

## Compilar y flashear

Se usa el `arduino-cli` que trae el Arduino IDE, con el core **esp32 3.3.x**. No compila con el core 2.x.

```bash
CLI="/c/Program Files/Arduino IDE/resources/app/lib/backend/resources/arduino-cli.exe"
"$CLI" compile --fqbn esp32:esp32:esp32s3 flight_controller
"$CLI" upload  --fqbn esp32:esp32:esp32s3 -p COMxx flight_controller
# transmisor: esp32:esp32:esp32s3 o esp32:esp32:esp32 según la placa
"$CLI" compile --fqbn esp32:esp32:esp32s3 transmitter
```

Pruebas en el PC. Usan g++ o clang++ si están instalados; si no, zig con `pip install ziglang`:

```bash
bash tests/host/run_tests.sh
```

## Simulador (HIL y SITL)

El controlador corre el código real y el PC hace de "mundo": física del dron, IMU y ESC.
Las señales son las mismas que en el dron real:

- **IMU → controlador:** los 14 bytes que el ICM-42688-P entrega por SPI (temperatura, acelerómetro y gyro en big-endian, en los ejes del chip), decodificados por la **misma** función que usa el driver. Si `IMU_AXIS_MAP`/`IMU_AXIS_SIGN` están mal, el dron simulado también vuelca.
- **Controlador → motores:** las tramas DShot completas de 16 bits, con su CRC. El ESC simulado las valida, se arma tras 300 ms de "parado" y corta si deja de recibirlas, como un BLHeli.
- **Batería:** los milivoltios que habría en el pin del divisor, con la caída de voltaje bajo carga.
- **Mando:** en HIL llega por ESP-NOW desde el transmisor, igual que en vuelo.

```
[PC: física 1 kHz + vista 3D]  ⇄ USB ⇄  [ESP32-S3: control real]  ⇠ ESP-NOW ⇢  [ESP32: mando web]  ⇠ Wi-Fi ⇢  [celular]
```

Instalación, una sola vez: `pip install pyserial ziglang`. `ziglang` solo hace falta para el SITL; si tienes g++ o clang++, se usa ese.

**Sin hardware (SITL).** El mismo `FlightCore` compilado para el PC. El mando son los sticks de la página:

```bash
python simulator/run.py --sitl          # abre http://127.0.0.1:8765 en el navegador
```

**Con el ESP32-S3 (HIL).**

1. Flashea el controlador en modo simulación:
   ```bash
   "$CLI" compile --fqbn esp32:esp32:esp32s3 --build-property "compiler.cpp.extra_flags=-DHIL_MODE=1" flight_controller
   "$CLI" upload  --fqbn esp32:esp32:esp32s3 -p COMxx flight_controller
   ```
   También puedes poner `#define HIL_MODE 1` en `config.h`. En este modo el S3 **no** usa el IMU ni los pines de motor.
   Conecta el cable al conector **UART/COM** de la DevKitC-1, que es por donde sale `Serial` con la configuración por defecto, a 921600 baudios. Si compilas con `CDCOnBoot=cdc`, usa el conector USB.
2. Flashea el transmisor en el ESP32 normal. Por defecto usa el mando web (`TX_INPUT_WEB` en `tx_config.h`):
   ```bash
   "$CLI" compile --fqbn esp32:esp32:esp32 transmitter
   "$CLI" upload  --fqbn esp32:esp32:esp32 -p COMyy transmitter
   ```
3. Conecta el celular a la red **DRON-MANDO** (clave `dron1234`, cámbiala en `tx_config.h`) y abre **http://192.168.4.1**. Pon el celular en horizontal y pulsa "Pantalla completa".
4. Arranca el simulador con el puerto del S3 (`python simulator/run.py --list` muestra los puertos):
   ```bash
   python simulator/run.py --port COMxx
   ```
5. Espera a que diga "listo para armar". Luego, en el celular: throttle abajo, ARMAR y sube el throttle.

**Qué hay en la página del simulador:**

- **Vista 3D:** cámara de persecución, observador, desde arriba o libre. El panel muestra la actitud real contra la que estima el controlador.
- **Gráficas:** consigna, gyro filtrado y velocidad real por eje; actitud real contra estimada; los 4 motores.
- **Ajuste PID:** cambia P/I/D/FF en marcha (comando `pid` de la consola, sin recompilar).
  - "Golpe roll/pitch/yaw" mide cuánto tarda en quedarse quieto y cuántas veces oscila.
  - Cuando te guste, copia el bloque "Para config.h".
- **Entorno:** viento, turbulencia, ráfagas y nivel de vibración de los motores. También "Dron al suelo", "Reiniciar controlador" y "Grabar CSV", que guarda en `simulator/logs/`.
- **Consola:** los mismos comandos que la consola serie (`status`, `pid`, `motor 1 8`...).
- **Mantener altura:** el simulador manda el barómetro MS5611 como el chip real: la PROM con su CRC y las lecturas crudas D1/D2 de 24 bits a 50 Hz, con el ruido del datasheet. En "Entorno" puedes desconectarlo para probar qué pasa si falla. Las ganancias se ajustan con `pid alt <kp> <vel_kp> <vel_ki>`.

El comando `pid` también existe en el dron real. Por ejemplo, `pid roll 0.0012 0.012 0.000012` cambia el PID de roll en RAM. Tiene topes de seguridad y se pierde al reiniciar.

Pruebas del simulador: `cd simulator && python -m pytest --cov=sim`.

## Puesta en marcha, paso a paso (SIN HÉLICES hasta el paso 7)

1. **IMU.** Conecta solo el IMU y el USB, sin batería. En la consola (115200) debe salir `calibrando gyro` y luego `listo`. Si dice `WHO_AM_I = 0x..`, revisa el cableado SPI y CS. Si dice `no llegan interrupciones`, revisa INT1.
2. **Orientación.** Escribe `imu` y comprueba lo siguiente. Si algún signo sale al revés, corrige `IMU_AXIS_MAP` / `IMU_AXIS_SIGN` en `config.h`. **No sigas hasta que esté bien: un signo al revés vuelca el dron al despegar.**
   - Ala derecha abajo → roll positivo.
   - Nariz arriba → pitch positivo.
   - Nariz a la derecha → `gz` positivo.
3. **Transmisor.** Flashéalo y pulsa `r` en su consola para ver las lecturas crudas. Ajusta `THR_RAW_MIN/MAX` y los `INVERT_*` en `tx_config.h`. En la consola del dron, `status` muestra el mando recibido. Debe dar roll + a la derecha, pitch + con el stick **hacia atrás**, yaw + a la derecha y throttle de 0 a 1.
4. **Batería.** Con la LiPo conectada, compara el `status` con un multímetro y ajusta `BATT_CAL`.
5. **Motores.** Todavía sin hélices, usa `motor 1 8`, `motor 2 8`, etc. Cada motor debe ser el de la posición indicada. Sentidos de giro vistos desde arriba: M1 horario, M2 antihorario, M3 antihorario, M4 horario. Para invertir uno, usa el configurador del ESC o cruza 2 de sus 3 cables.
6. **Armado y failsafe.** Arma en modo ángulo con throttle al 20 %. Al inclinar el dron con la mano, los motores del lado que baja deben acelerar. Luego apaga el transmisor: los motores pasan a `FAILSAFE_THROTTLE` y a los 5 s se detienen.
7. **Primer vuelo.** En campo abierto, lejos de personas, en modo ángulo, con subidas cortas a 1 m. Anota el throttle de hover y pon `FAILSAFE_THROTTLE` un poco por debajo.

## Ajuste de PID (en `config.h`)

Los valores de partida son conservadores.

- **P de roll y pitch:** súbelo hasta que aparezca una oscilación rápida al soltar los sticks y luego bájalo un 20–30 %.
- **D:** súbelo para frenar el rebote al final de un giro. Si los motores salen calientes, hay demasiado D o poco filtro.
- **I:** súbelo si el dron no mantiene el ángulo con viento o se va hacia un lado.
- **Vibración:** si `status` muestra oscilación a una frecuencia fija, pon esa frecuencia en `GYRO_NOTCH_HZ`.
- En el modo ángulo, `ANGLE_KP` controla lo "firme" que se nivela.

## Estado de verificación

| Nivel | Qué | Estado |
|---|---|---|
| V1 | Lógica portable (filtros, Mahony, PID, mezclador, armado, protocolo, DShot, sticks) | **OK**: 100 comprobaciones en el PC |
| V1 | Simulación en lazo cerrado (cuerpo rígido de un 5", motores de 1.er orden) | **OK**: sigue ±2° en ángulo, ±10 % en acro, se recupera de un golpe de 300 °/s y el failsafe nivela y corta. Invertir el signo de roll del mezclador hace fallar la simulación, así que la prueba detecta ese error. |
| V2 | Análisis estático (`embedded_lint`) | **OK**: sin hallazgos abiertos |
| V3 | Compilado para el target, core esp32 3.3.11 | **OK**: dron (S3) 915 KB / 46 KB de RAM; transmisor (S3 y ESP32 clásico) |
| V1 | Modo HIL: decodificación del IMU, tramas serie, comando `pid`, ganancias en marcha | **OK**: 149 comprobaciones en total |
| V1 | Simulador: protocolo idéntico al firmware, física, ESC, lazo completo con el SITL, servidor | **OK**: 36 pruebas con pytest, 93 % de cobertura (falta el puerto serie real) |
| V3 | Compilado en modo HIL (S3) y transmisor con mando web (ESP32 clásico y S3) | **OK** |
| V1 | Barómetro y mantener altura: fórmulas del MS5611 contra el ejemplo del datasheet, estimador, vuelo vertical cerrado (quieto ±10 cm, aterrizaje, failsafe que baja y desarma) | **OK**: 192 comprobaciones |
| V1 | Mantener altura con el simulador 6DOF y el SITL (despegue, quieto al soltar, failsafe) | **OK**: 42 pruebas con pytest |
| V4 | HIL con el ESP32-S3 real y mando web en el celular | **OK**: enlace 100 %, tiempo real |
| V4 | Barómetro MS5611 real por I2C | **Pendiente**: compila, sin probar con el chip |
| V4 | Probado en hardware | **Pendiente**: sigue los pasos de arriba |

La prueba de `tests/host` supone que el acelerómetro ve la gravedad, un vuelo casi estático. El simulador 6DOF sí modela la aceleración real, y confirma que el modo ángulo deriva mientras el dron acelera o hay viento. Por ejemplo, en una inclinación sostenida a 20° el estimador llegó a quedarse ~10° corto. Se ve en la gráfica "actitud".

**Pendiente de verificar antes de volar:**
- Los valores de registro del ICM-42688-P en `drivers/icm42688.cpp`, contra el *Register Map* del datasheet DS-000347.
- La forma de onda DShot con osciloscopio o analizador lógico: el bit debe durar 1,67 µs, el "1" 1,25 µs en alto y el "0" 0,625 µs.
- El tiempo máximo del lazo (`status`), que debe quedar muy por debajo de 1000 µs.

## Limitaciones de esta versión (prototipo, E1)

- **Sin barómetro ni GPS:** no mantiene altitud ni posición. Es la fase 2; los pines I2C 8/9 están reservados.
- **ESP-NOW sin cifrar:** `LINK_NET_ID` evita interferencias accidentales, no ataques. El alcance está en el orden de 100–200 m con línea de vista. Para más alcance hace falta ExpressLRS.
- **Los PID no se guardan en NVS:** se ajustan en marcha con `pid`, pero al reiniciar vuelven los de `config.h`. Tampoco hay blackbox en el dron ni detección de choques.
- **Mando web:** el Wi-Fi del celular tiene más latencia (~20–50 ms) y altibajos que unos sticks físicos. Sirve para la simulación y para el modo ángulo; para volar en acro, usa `TX_INPUT_STICKS`. Si la página se oculta o pierde la conexión 300 ms, el transmisor deja de enviar y el dron entra en failsafe.
