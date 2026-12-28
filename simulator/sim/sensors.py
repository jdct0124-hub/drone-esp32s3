"""Modelos de lo que ve y lo que mueve el controlador: el IMU y los ESC.

El IMU produce los mismos 14 bytes que el ICM-42688-P entrega por SPI
(temperatura, acelerometro y gyro en big-endian, en ejes del chip), con el
mismo fondo de escala que configura el driver (+-2000 dps, +-8 g).
Los ESC reciben las tramas DShot de 16 bits y hacen lo que hace un BLHeli:
validar el CRC, armarse tras recibir "parado" un rato y cortar si la senal se pierde.
"""
from __future__ import annotations

import math
import random
import struct
from typing import Sequence

from .hil_proto import dshot_decode

GYRO_LSB_PER_DPS = 16.4
ACCEL_LSB_PER_G = 4096.0
TEMP_LSB_PER_C = 132.48
G = 9.80665
_BURST = struct.Struct('>7h')


def _clip16(v: float) -> int:
    return max(-32767, min(32767, int(round(v))))


class ImuModel:
    """Gyro + acelerometro con sesgo, ruido y vibracion de los motores."""

    def __init__(self, axis_map: Sequence[int], axis_sign: Sequence[int],
                 seed: int | None = None, vibration: float = 1.0) -> None:
        self.axis_map = list(axis_map)
        self.axis_sign = list(axis_sign)
        self.rng = random.Random(seed)
        self.vibration = vibration
        self.temp_c = 35.0
        # Valores tipicos del ICM-42688-P (datasheet: ZRO +-0.5 dps, ruido 2.8 mdps/rtHz).
        self.gyro_bias = [self.rng.gauss(0.0, 0.4) for _ in range(3)]
        self.accel_bias = [self.rng.gauss(0.0, 0.01) for _ in range(3)]
        self.gyro_noise_dps = 0.07
        self.accel_noise_g = 0.002
        # Vibracion a fondo de motor: dps y g, repartida en ejes al azar por motor.
        self.gyro_vib_dps = 6.0
        self.accel_vib_g = 0.6
        self._phase = [self.rng.uniform(0, 2 * math.pi) for _ in range(4)]
        self._vib_dir = [self._unit() for _ in range(4)]

    def _unit(self) -> list[float]:
        v = [self.rng.gauss(0, 1) for _ in range(3)]
        n = math.sqrt(sum(c * c for c in v)) or 1.0
        return [c / n for c in v]

    def sample(self, w_body: Sequence[float], specific_force: Sequence[float],
               rpm: Sequence[float], rpm_ref: float, dt: float) -> bytes:
        """w_body en rad/s y specific_force en m/s^2 (FRD). Devuelve los 14 bytes."""
        vib = [0.0, 0.0, 0.0]
        if self.vibration > 0:
            for i in range(4):
                self._phase[i] = (self._phase[i] + rpm[i] / 60.0 * 2 * math.pi * dt) % (2 * math.pi)
                level = (rpm[i] / rpm_ref) ** 2 * math.sin(self._phase[i])
                for k in range(3):
                    vib[k] += level * self._vib_dir[i][k]
        gauss = self.rng.gauss
        gyro = [math.degrees(w_body[k]) + self.gyro_bias[k] + gauss(0, self.gyro_noise_dps)
                + self.vibration * self.gyro_vib_dps * vib[k] for k in range(3)]
        acc = [specific_force[k] / G + self.accel_bias[k] + gauss(0, self.accel_noise_g)
               + self.vibration * self.accel_vib_g * vib[(k + 1) % 3] for k in range(3)]
        return self.encode(gyro, acc, self.temp_c)

    def encode(self, gyro_dps: Sequence[float], accel_g: Sequence[float], temp_c: float) -> bytes:
        """Del cuerpo (FRD) a los ejes del chip, inverso de icm42688_decode()."""
        chip_g = [0.0, 0.0, 0.0]
        chip_a = [0.0, 0.0, 0.0]
        for i in range(3):
            chip_g[self.axis_map[i]] = self.axis_sign[i] * gyro_dps[i]
            chip_a[self.axis_map[i]] = self.axis_sign[i] * accel_g[i]
        return _BURST.pack(
            _clip16((temp_c - 25.0) * TEMP_LSB_PER_C),
            *(_clip16(a * ACCEL_LSB_PER_G) for a in chip_a),
            *(_clip16(g * GYRO_LSB_PER_DPS) for g in chip_g))


def decode_burst(regs: bytes, axis_map: Sequence[int], axis_sign: Sequence[int]):
    """Igual que icm42688_decode() del firmware (para pruebas). (gyro, accel, temp)"""
    t, ax, ay, az, gx, gy, gz = _BURST.unpack(regs)
    acc_chip = (ax / ACCEL_LSB_PER_G, ay / ACCEL_LSB_PER_G, az / ACCEL_LSB_PER_G)
    gyr_chip = (gx / GYRO_LSB_PER_DPS, gy / GYRO_LSB_PER_DPS, gz / GYRO_LSB_PER_DPS)
    gyro = [axis_sign[i] * gyr_chip[axis_map[i]] for i in range(3)]
    acc = [axis_sign[i] * acc_chip[axis_map[i]] for i in range(3)]
    return gyro, acc, t / TEMP_LSB_PER_C + 25.0


def _cdiv(a: int, b: int) -> int:
    """Division entera de C (trunca hacia cero), no la de Python (redondea hacia abajo)."""
    q = abs(a) // abs(b)
    return q if (a >= 0) == (b >= 0) else -q


def ms5611_crc4(prom: Sequence[int]) -> int:
    """CRC de 4 bits de la PROM (nota AN520), igual que el firmware."""
    words = list(prom)
    words[7] &= 0xFF00
    rem = 0
    for cnt in range(16):
        rem ^= (words[cnt >> 1] & 0x00FF) if cnt & 1 else (words[cnt >> 1] >> 8)
        for _ in range(8):
            rem = ((rem << 1) ^ 0x3000) if rem & 0x8000 else (rem << 1)
    return (rem >> 12) & 0x0F


def ms5611_compute(prom: Sequence[int], d1: int, d2: int) -> tuple[int, int]:
    """Igual que ms5611_compute() del firmware: (presion Pa, temperatura centigrados*100)."""
    c1, c2, c3, c4, c5, c6 = prom[1:7]
    dt = d2 - c5 * 256
    temp = 2000 + _cdiv(dt * c6, 8388608)
    off = c2 * 65536 + _cdiv(c4 * dt, 128)
    sens = c1 * 32768 + _cdiv(c3 * dt, 256)
    if temp < 2000:
        t2 = _cdiv(dt * dt, 2147483648)
        d = temp - 2000
        off2 = _cdiv(5 * d * d, 2)
        sens2 = _cdiv(5 * d * d, 4)
        if temp < -1500:
            e = temp + 1500
            off2 += 7 * e * e
            sens2 += _cdiv(11 * e * e, 2)
        temp -= t2
        off -= off2
        sens -= sens2
    return _cdiv(_cdiv(d1 * sens, 2097152) - off, 32768), temp


def pressure_at(alt_m: float) -> float:
    """Atmosfera estandar: presion (Pa) a una altura sobre el nivel del mar."""
    return 101325.0 * (1.0 - alt_m / 44330.0) ** (1.0 / 0.190295)


class Ms5611Model:
    """Barometro MS5611: genera las lecturas crudas D1/D2 que dan la presion pedida."""

    # Coeficientes del ejemplo del datasheet; prom[7] lleva el CRC.
    BASE_PROM = [0, 40127, 36924, 23317, 23282, 33464, 28312, 0]

    def __init__(self, seed: int | None = None, site_alt_m: float = 1500.0) -> None:
        self.rng = random.Random(seed)
        prom = list(self.BASE_PROM)
        prom[7] = (prom[7] & 0xFFF0) | ms5611_crc4(prom)
        self.prom = prom
        self.site_alt_m = site_alt_m    # altura del lugar sobre el mar (Colombia: ~1500 m)
        self.temp_c = 28.0
        self.noise_pa = 1.2             # datasheet: 0.012 mbar RMS a OSR 4096
        self.weather_pa = 0.0           # deriva lenta de la presion (clima)

    def encode(self, pressure_pa: float, temp_c: float) -> tuple[int, int]:
        """Inversa exacta de ms5611_compute (1.er orden, T >= 20 C)."""
        c1, c2, c3, c4, c5, c6 = self.prom[1:7]
        temp = max(2001, int(round(temp_c * 100)))
        dt = -(-(temp - 2000) * 8388608 // c6)  # hacia arriba: el firmware trunca dT*C6/2^23
        d2 = dt + c5 * 256
        off = c2 * 65536 + _cdiv(c4 * dt, 128)
        sens = c1 * 32768 + _cdiv(c3 * dt, 256)
        d1 = int(round((pressure_pa * 32768 + off) * 2097152 / sens))
        return max(0, min(0xFFFFFF, d1)), max(0, min(0xFFFFFF, d2))

    def sample(self, alt_m: float, dt: float) -> tuple[int, int]:
        self.weather_pa += self.rng.gauss(0, 0.02) * math.sqrt(dt)
        p = pressure_at(self.site_alt_m + alt_m) + self.weather_pa + self.rng.gauss(0, self.noise_pa)
        return self.encode(p, self.temp_c)


class Esc:
    """Un ESC con DShot: lo que el motor realmente recibe."""

    ARM_ZERO_S = 0.3        # necesita "parado" este tiempo para armarse
    SIGNAL_TIMEOUT_S = 0.1  # sin tramas validas -> motor parado y desarmado

    def __init__(self) -> None:
        self.armed = False
        self.fraction = 0.0
        self.value = 0
        self.crc_errors = 0
        self.frames = 0
        self._zero_since: float | None = None
        self._last_t = -1.0

    def on_frame(self, frame16: int, t: float) -> None:
        value = dshot_decode(frame16)
        if value is None:
            self.crc_errors += 1
            return
        self.frames += 1
        self._last_t = t
        self.value = value
        if not self.armed:
            if value == 0:
                if self._zero_since is None:
                    self._zero_since = t
                if t - self._zero_since >= self.ARM_ZERO_S:
                    self.armed = True
            else:
                self._zero_since = None
            self.fraction = 0.0
            return
        # 0 = parado, 1..47 = comandos especiales (no mueven el motor).
        self.fraction = 0.0 if value < 48 else (value - 48) / 1999.0

    def update(self, t: float) -> None:
        if self.armed and t - self._last_t > self.SIGNAL_TIMEOUT_S:
            self.armed = False
            self.fraction = 0.0
            self._zero_since = None
