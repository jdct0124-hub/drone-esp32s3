"""Canal de bytes con el controlador: el ESP32-S3 por USB o el SITL local.

Los dos entregan y reciben exactamente los mismos bytes (protocolo HIL), asi
el resto del simulador no sabe con cual esta hablando.
"""
from __future__ import annotations

import os
import shutil
import subprocess
import sys
import threading
import time

ROOT = os.path.normpath(os.path.join(os.path.dirname(__file__), '..', '..'))
SITL_EXE = os.path.join(ROOT, 'simulator', 'build',
                        'fc_sitl.exe' if os.name == 'nt' else 'fc_sitl')


class _Reader:
    """Hilo que acumula lo recibido; read() lo entrega sin bloquear."""

    def __init__(self, read_chunk) -> None:
        self._buf = bytearray()
        self._lock = threading.Lock()
        self._read_chunk = read_chunk
        self.alive = True
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self) -> None:
        while self.alive:
            try:
                data = self._read_chunk()
            except (OSError, ValueError):
                data = b''
            if not data:
                if self.alive:
                    time.sleep(0.001)
                continue
            with self._lock:
                self._buf += data

    def read(self) -> bytes:
        with self._lock:
            data = bytes(self._buf)
            self._buf.clear()
        return data


class SerialTransport:
    name = 'hil'

    def __init__(self, port: str, baud: int) -> None:
        import serial  # pyserial
        self.port = port
        ser = serial.Serial()
        ser.port = port
        ser.baudrate = baud
        ser.timeout = 0.002
        # DTR/RTS en reposo: en las devkit mueven EN/IO0 y reiniciarian el ESP32.
        ser.dtr = False
        ser.rts = False
        ser.open()
        self.ser = ser
        self.description = 'ESP32-S3 en %s' % port
        # Devuelve apenas llega algo: esperar a llenar un bloque suma latencia al lazo.
        self._reader = _Reader(lambda: ser.read(max(1, ser.in_waiting)))

    def write(self, data: bytes) -> None:
        if data:
            self.ser.write(data)

    def read(self) -> bytes:
        return self._reader.read()

    def reset_target(self) -> None:
        """Pulso en EN (via RTS), como hace esptool: reinicia el ESP32."""
        self.ser.rts = True
        time.sleep(0.1)
        self.ser.rts = False

    def close(self) -> None:
        self._reader.alive = False
        self.ser.close()


def build_sitl(force: bool = False) -> str:
    """Compila el SITL si falta o si cambio el firmware. Devuelve la ruta."""
    sources = [os.path.join(ROOT, 'simulator', 'sitl', 'sitl_main.cpp')]
    ctrl = os.path.join(ROOT, 'flight_controller', 'src', 'control')
    sources += [os.path.join(ctrl, f) for f in sorted(os.listdir(ctrl)) if f.endswith('.cpp')]
    deps = list(sources)
    for sub in ('control', 'common', 'drivers'):
        d = os.path.join(ROOT, 'flight_controller', 'src', sub)
        deps += [os.path.join(d, f) for f in os.listdir(d) if f.endswith('.h')]
    deps.append(os.path.join(ROOT, 'flight_controller', 'src', 'config.h'))
    if not force and os.path.exists(SITL_EXE):
        exe_time = os.path.getmtime(SITL_EXE)
        if all(os.path.getmtime(d) <= exe_time for d in deps):
            return SITL_EXE

    if shutil.which('g++'):
        cxx = ['g++']
    elif shutil.which('clang++'):
        cxx = ['clang++']
    else:
        cxx = [sys.executable, '-m', 'ziglang', 'c++', '-Wno-nullability-completeness']
    os.makedirs(os.path.dirname(SITL_EXE), exist_ok=True)
    cmd = cxx + ['-std=c++17', '-O2', '-Wall', '-Wextra'] + sources + ['-o', SITL_EXE]
    print('[sitl] compilando el controlador para el PC...')
    res = subprocess.run(cmd, capture_output=True, text=True)
    if res.returncode != 0:
        raise RuntimeError('no compilo el SITL:\n' + res.stderr[-3000:] +
                           '\n(instala un compilador: pip install ziglang)')
    return SITL_EXE


class SitlTransport:
    name = 'sitl'

    def __init__(self) -> None:
        self.exe = build_sitl()
        self.description = 'SITL (controlador compilado para el PC)'
        self._start()

    def _start(self) -> None:
        self.proc = subprocess.Popen([self.exe], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                     bufsize=0)
        out = self.proc.stdout
        self._reader = _Reader(lambda: out.read1(4096) if hasattr(out, 'read1') else out.read(4096))

    def write(self, data: bytes) -> None:
        if data and self.proc.poll() is None:
            try:
                self.proc.stdin.write(data)
            except OSError:
                pass

    def read(self) -> bytes:
        return self._reader.read()

    def reset_target(self) -> None:
        self.close()
        self._start()

    def close(self) -> None:
        self._reader.alive = False
        try:
            self.proc.stdin.close()
        except OSError:
            pass
        try:
            self.proc.wait(timeout=1)
        except subprocess.TimeoutExpired:
            self.proc.kill()
