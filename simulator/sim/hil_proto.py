"""Protocolo HIL (espejo de flight_controller/src/common/hil_protocol.h).

Trama: A5 5A | tipo | len | payload | crc16 LE (CRC-16/CCITT-FALSE de
tipo+len+payload). Lo que no es trama es texto de la consola del dron.
"""
import binascii
import struct

SYNC = b'\xA5\x5A'
MAX_PAYLOAD = 96

HIL_IMU = 0x01
HIL_RC = 0x02
HIL_LINE = 0x03
HIL_BARO = 0x04
HIL_MOTOR = 0x81
HIL_DEBUG = 0x82

IMU_FMT = struct.Struct('<IH14sH')                 # t_us, seq, regs, vbat_pin_mv
RC_FMT = struct.Struct('<HhhhB')                   # throttle, roll, pitch, yaw, flags
MOTOR_FMT = struct.Struct('<H4H')                  # seq, dshot[4]
DEBUG_FMT = struct.Struct('<HBB3f3f3f3f4fBH4fB')   # ver HilDebug
BARO_FMT = struct.Struct('<8HII')                  # prom[8], d1, d2

RC_FLAG_ARM = 1 << 0
RC_FLAG_ANGLE = 1 << 1
RC_FLAG_ALT = 1 << 2
ALT_ACTIVE, ALT_FLYING, ALT_BARO_OK, ALT_HOLDING = 1, 2, 4, 8
RC_STICK_MAX = 500
RC_THROTTLE_MAX = 1000

STATE_NAMES = {0: 'DESARMADO', 1: 'ARMADO', 2: 'FAILSAFE'}
BLOCK_NAMES = {
    0: 'listo para armar', 1: 'sin enlace con el transmisor', 2: 'throttle no esta abajo',
    3: 'dron inclinado', 4: 'IMU calibrando', 5: 'bateria baja o no conectada',
    6: 'prueba de motores activa', 7: 'FALLA DE IMU (reinicia)',
    8: 'modo altura sin barometro',
}


def crc16(data):
    """CRC-16/CCITT-FALSE, igual que link_crc16() del firmware."""
    return binascii.crc_hqx(data, 0xFFFF)


def frame(ftype, payload):
    if len(payload) > MAX_PAYLOAD:
        raise ValueError('payload demasiado largo')
    body = bytes((ftype, len(payload))) + payload
    return SYNC + body + struct.pack('<H', crc16(body))


def imu_frame(t_us, seq, regs, vbat_pin_mv):
    return frame(HIL_IMU, IMU_FMT.pack(t_us & 0xFFFFFFFF, seq & 0xFFFF, regs,
                                       max(0, min(65535, int(vbat_pin_mv)))))


def rc_frame(throttle, roll, pitch, yaw, arm, angle_mode, alt_hold=False):
    """throttle 0..1, sticks -1..1 -> mismas unidades que RcPacket."""
    flags = ((RC_FLAG_ARM if arm else 0) | (RC_FLAG_ANGLE if angle_mode else 0)
             | (RC_FLAG_ALT if alt_hold else 0))

    def stick(v):
        return int(round(max(-1.0, min(1.0, v)) * RC_STICK_MAX))
    thr = int(round(max(0.0, min(1.0, throttle)) * RC_THROTTLE_MAX))
    return frame(HIL_RC, RC_FMT.pack(thr, stick(roll), stick(pitch), stick(yaw), flags))


def baro_frame(prom, d1, d2):
    return frame(HIL_BARO, BARO_FMT.pack(*prom, d1 & 0xFFFFFF, d2 & 0xFFFFFF))


def line_frame(text):
    return frame(HIL_LINE, text.encode('ascii', 'replace')[:63])


def decode_motor(payload):
    seq, *frames = MOTOR_FMT.unpack(payload)
    return seq, frames


def decode_debug(payload):
    v = DEBUG_FMT.unpack(payload)
    return {
        'seq': v[0], 'state': v[1], 'block': v[2],
        'att': v[3:6], 'rate_sp': v[6:9], 'gyro_f': v[9:12], 'pid': v[12:15],
        'rc': v[15:19], 'rc_flags': v[19], 'loop_us': v[20],
        'alt': v[21:25], 'alt_flags': v[25],
    }


def dshot_frame(value, telemetry=False):
    """Igual que dshot_frame() del firmware (para pruebas)."""
    v = ((value & 0x7FF) << 1) | (1 if telemetry else 0)
    return (v << 4) | ((v ^ (v >> 4) ^ (v >> 8)) & 0x0F)


def dshot_decode(frame16):
    """Lo que hace el ESC: valida el CRC y extrae el valor. None si es invalida."""
    v = frame16 >> 4
    if (v ^ (v >> 4) ^ (v >> 8)) & 0x0F != frame16 & 0x0F:
        return None
    return v >> 1


class Parser:
    """Separa tramas y texto de un flujo de bytes."""

    def __init__(self):
        self.buf = bytearray()
        self.text = bytearray()
        self.crc_errors = 0

    def feed(self, data):
        """Devuelve (lista de (tipo, payload), lista de lineas de texto)."""
        self.buf += data
        frames = []
        while True:
            i = self.buf.find(SYNC)
            if i < 0:
                # Todo es texto salvo un posible A5 al final (inicio de trama).
                keep = 1 if self.buf.endswith(b'\xA5') else 0
                self.text += self.buf[:len(self.buf) - keep]
                del self.buf[:len(self.buf) - keep]
                break
            if i:
                self.text += self.buf[:i]
                del self.buf[:i]
            if len(self.buf) < 4:
                break
            ln = self.buf[3]
            if ln > MAX_PAYLOAD:
                self.crc_errors += 1
                del self.buf[:2]
                continue
            total = ln + 6
            if len(self.buf) < total:
                break
            body = bytes(self.buf[2:4 + ln])
            got = self.buf[4 + ln] | (self.buf[5 + ln] << 8)
            if got == crc16(body):
                frames.append((body[0], body[2:]))
                del self.buf[:total]
            else:
                self.crc_errors += 1
                del self.buf[:2]  # resincroniza en el siguiente A5 5A
        return frames, self._take_lines()

    def _take_lines(self):
        lines = []
        while True:
            j = self.text.find(b'\n')
            if j < 0:
                break
            raw = bytes(self.text[:j]).rstrip(b'\r')
            del self.text[:j + 1]
            line = raw.decode('utf-8', 'replace')
            # El ROM del ESP32 arranca a 115200: a 921600 se ve como basura.
            if line.count('�') + sum(c < ' ' and c != '\t' for c in line) <= len(line) // 4:
                lines.append(line)
        if len(self.text) > 512:  # basura sin salto de linea (arranque a otro baudrate)
            self.text.clear()
        return lines
