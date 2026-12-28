// Consola por USB (115200). Comandos:
//   help                    lista de comandos
//   status                  estado, bateria, enlace, tiempos del lazo
//   imu                     activa/desactiva la impresion de actitud a 10 Hz
//   motor <0-4> <pct>       prueba de motores SIN HELICES (0 = todos), 3 s
//   stop                    detiene la prueba de motores
#pragma once
#include "../drivers/battery.h"
#include "../link/rc_link.h"

void console_poll(RcLink &link, Battery &battery);
