"""Simulador del dron: fisica en el PC, controlador en el ESP32-S3 (HIL) o en el PC (SITL).

    python simulator/run.py --sitl            sin hardware (controlador compilado para el PC)
    python simulator/run.py --port COM5       con el ESP32-S3 flasheado con HIL_MODE 1
    python simulator/run.py --list            lista los puertos serie

Luego abre http://127.0.0.1:8765 en Chrome.
"""
from __future__ import annotations

import argparse
import os
import sys
import threading
import webbrowser

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from sim import fc_config  # noqa: E402
from sim.runner import Runner  # noqa: E402
from sim.server import make_server  # noqa: E402
from sim.transport import SerialTransport, SitlTransport  # noqa: E402


def list_ports() -> None:
    from serial.tools import list_ports as lp
    ports = list(lp.comports())
    if not ports:
        print('no hay puertos serie')
    for p in ports:
        print('%-8s %s' % (p.device, p.description))


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    src = ap.add_mutually_exclusive_group(required=True)
    src.add_argument('--port', help='puerto del ESP32-S3 (COMx)')
    src.add_argument('--sitl', action='store_true', help='controlador en el PC, sin hardware')
    src.add_argument('--list', action='store_true', help='listar puertos serie')
    ap.add_argument('--baud', type=int, default=None, help='por defecto HIL_BAUD de config.h')
    ap.add_argument('--http', type=int, default=8765, help='puerto de la pagina web')
    ap.add_argument('--no-browser', action='store_true')
    args = ap.parse_args()

    if args.list:
        list_ports()
        return 0
    if args.sitl:
        transport = SitlTransport()
    else:
        baud = args.baud or fc_config.load()['HIL_BAUD']
        transport = SerialTransport(args.port, baud)
        # Arranque limpio: el ESP32 calibra con los datos de esta simulacion (y se
        # borra una "falla de IMU" que haya quedado de una sesion anterior).
        transport.reset_target()

    runner = Runner(transport)
    runner.start()
    server = make_server(runner, port=args.http)
    url = 'http://127.0.0.1:%d' % args.http
    print('%s\nsimulador en %s  (Ctrl+C para salir)' % (transport.description, url))
    if not args.no_browser:
        threading.Timer(0.8, lambda: webbrowser.open(url)).start()
    try:
        server.serve_forever(poll_interval=0.2)
    except KeyboardInterrupt:
        pass
    finally:
        runner.stop()
        transport.close()
        server.server_close()
    return 0


if __name__ == '__main__':
    sys.exit(main())
