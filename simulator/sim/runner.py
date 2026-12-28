"""Lazo del simulador: fisica a 1 kHz sincronizada con el controlador.

Cada paso de 1 ms: la fisica avanza con lo que tienen los ESC, se genera una
muestra del IMU y se envia. El controlador responde con las tramas DShot de
esa muestra. Se permiten hasta WINDOW muestras sin respuesta: eso es la
latencia del lazo (como el retardo IMU -> motor de un dron real) y hace que
el ritmo no dependa de la latencia del USB. Si el controlador no responde,
la fisica sigue (los ESC cortan por falta de senal, como en la realidad).
"""
from __future__ import annotations

import collections
import csv
import math
import os
import queue
import random
import re
import threading
import time

from . import fc_config
from . import hil_proto as hp
from .physics import Quad, quat_to_euler
from .sensors import Esc, ImuModel, Ms5611Model

DT = 0.001
WINDOW = 4
RC_PERIOD_S = 0.01          # mando a 100 Hz (como el transmisor)
BARO_EVERY = 20             # barometro a 50 Hz (MS5611 a OSR 4096)
FC_TIMEOUT_S = 0.25         # sin respuesta -> la fisica sigue sola
MAX_LAG_S = 0.1             # atraso mayor -> se descarta (no se recupera de golpe)
SNAPSHOT_PERIOD_S = 1 / 30
SERIES_MAX = 4000
LOG_MAX = 400

_PID_LINE = re.compile(r'^pid (roll|pitch|yaw) (\S+) (\S+) (\S+) (\S+)\s*$')
_ANGLE_LINE = re.compile(r'^pid angle (\S+)\s*$')
_ALT_LINE = re.compile(r'^pid alt (\S+) (\S+) (\S+)\s*$')
AXES = ('roll', 'pitch', 'yaw')

LOG_DIR = os.path.join(os.path.dirname(__file__), '..', 'logs')


class StepMetric:
    """Respuesta a un golpe: cuanto tarda en quedarse quieto y cuanto oscila."""

    SETTLE_DPS = 10.0
    SETTLE_HOLD_S = 0.2
    MAX_S = 3.0

    def __init__(self, axis: int, t0: float) -> None:
        self.axis = axis
        self.t0 = t0
        self.peak_deg = 0.0
        self.crossings = 0
        self._last_sign = 0
        self._quiet_since: float | None = None
        self._start_angle: float | None = None
        self.result: dict | None = None

    def update(self, t: float, rate_dps: float, angle_deg: float) -> bool:
        """Devuelve True cuando termino."""
        if self._start_angle is None:
            self._start_angle = angle_deg
        dev = angle_deg - self._start_angle
        if self.axis == 2:
            dev = (dev + 180) % 360 - 180
        self.peak_deg = max(self.peak_deg, abs(dev))
        sign = (rate_dps > 5) - (rate_dps < -5)
        if sign and self._last_sign and sign != self._last_sign:
            self.crossings += 1
        if sign:
            self._last_sign = sign
        if abs(rate_dps) < self.SETTLE_DPS:
            if self._quiet_since is None:
                self._quiet_since = t
            if t - self._quiet_since >= self.SETTLE_HOLD_S:
                self._finish(self._quiet_since - self.t0, True)
                return True
        else:
            self._quiet_since = None
        if t - self.t0 > self.MAX_S:
            self._finish(t - self.t0, False)
            return True
        return False

    def _finish(self, settle_s: float, settled: bool) -> None:
        self.result = {
            'axis': AXES[self.axis], 'settle_ms': round(settle_s * 1000),
            'settled': settled, 'peak_deg': round(self.peak_deg, 1),
            'oscillations': self.crossings // 2 if self.crossings else 0,
        }


class Runner:
    def __init__(self, transport, realtime: bool = True, seed: int | None = None) -> None:
        self.cfg = fc_config.load()
        self.transport = transport
        self.mode = transport.name
        self.realtime = realtime
        self.rng = random.Random(seed)
        self.quad = Quad()
        self.imu = ImuModel(self.cfg['IMU_AXIS_MAP'], self.cfg['IMU_AXIS_SIGN'], seed=seed)
        self.escs = [Esc() for _ in range(4)]
        self.baro = Ms5611Model(seed=seed)
        self.baro_enabled = True
        self.parser = hp.Parser()
        self.commands: queue.Queue = queue.Queue()
        self.lock = threading.Lock()

        self.t = 0.0                  # tiempo simulado (s)
        self.sent_seq = 0
        self.acked_seq = 0
        self.last_motor_wall = 0.0
        self.last_ack_wall = 0.0
        self.fc_alive = False
        self.fc_frames = 0
        self.debug: dict | None = None
        self.gains: dict = {}
        self.calibrated = False
        self.rc = {'throttle': 0.0, 'roll': 0.0, 'pitch': 0.0, 'yaw': 0.0,
                   'arm': False, 'angle': True, 'alt': False}
        self._next_rc_t = 0.0
        self._gains_asked_wall = 0.0

        self.wind_base = [0.0, 0.0, 0.0]
        self.gust = [0.0, 0.0, 0.0]
        self.turbulence = 0.0
        self._turb = [0.0, 0.0, 0.0]
        self._ext_torque = [0.0, 0.0, 0.0]
        self._ext_torque_until = 0.0

        self.series: collections.deque = collections.deque(maxlen=SERIES_MAX)
        self.series_index = 0
        self.log: collections.deque = collections.deque(maxlen=LOG_MAX)
        self.log_index = 0
        self.metric: StepMetric | None = None
        self.metrics: list = []
        self.max_alt = 0.0

        self._rec_file = None
        self._rec_writer = None
        self.recording_path = ''
        self.snapshot: dict = {}
        self.realtime_factor = 1.0
        self._running = False
        self._thread: threading.Thread | None = None
        self._wall0 = time.perf_counter()
        self._steps = 0
        self._next_snap = 0.0

    # ---------------------------------------------------------------- API
    def start(self) -> None:
        self._running = True
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._running = False
        if self._thread:
            self._thread.join(timeout=2)
        self._stop_recording()

    def command(self, cmd: dict) -> None:
        self.commands.put(cmd)

    def get_snapshot(self, series_from: int, log_from: int) -> dict:
        with self.lock:
            snap = dict(self.snapshot)
            first = self.series_index - len(self.series)
            start = max(series_from, first)
            snap['series'] = list(self.series)[start - first:] if start < self.series_index else []
            snap['series_next'] = self.series_index
            lfirst = self.log_index - len(self.log)
            lstart = max(log_from, lfirst)
            snap['log'] = list(self.log)[lstart - lfirst:] if lstart < self.log_index else []
            snap['log_next'] = self.log_index
        return snap

    def run_for(self, seconds: float) -> None:
        """Avanza sin tiempo real (pruebas): tan rapido como responda el controlador."""
        end = self.t + seconds
        while self.t < end:
            self._iteration(time.perf_counter())
            time.sleep(0.0001)

    # ---------------------------------------------------------------- lazo
    def _loop(self) -> None:
        self._wall0 = time.perf_counter()
        self._steps = 0
        rt_t, rt_wall = self.t, self._wall0
        while self._running:
            now = time.perf_counter()
            self._iteration(now)
            if now - rt_wall >= 1.0:
                self.realtime_factor = (self.t - rt_t) / (now - rt_wall)
                rt_t, rt_wall = self.t, now
            time.sleep(0.0005)

    def _iteration(self, now: float) -> None:
        self._handle_commands()
        self._receive(now)
        out = bytearray()
        if self.realtime:
            target = int((now - self._wall0) / DT)
            if target - self._steps > MAX_LAG_S / DT:
                self._wall0 = now - self._steps * DT
                target = self._steps
        else:
            target = self._steps + WINDOW
        while self._steps < target:
            outstanding = (self.sent_seq - self.acked_seq) & 0xFFFF
            if outstanding >= WINDOW:
                if now - self.last_ack_wall < FC_TIMEOUT_S:
                    break
                self.fc_alive = False
                self.acked_seq = self.sent_seq
            out += self._physics_step()
            self._steps += 1
            if self.mode == 'sitl' and self.t >= self._next_rc_t:
                self._next_rc_t = self.t + RC_PERIOD_S
                r = self.rc
                out += hp.rc_frame(r['throttle'], r['roll'], r['pitch'], r['yaw'], r['arm'], r['angle'],
                                   r['alt'])
        if out:
            self.transport.write(bytes(out))
        self._ask_gains(now)
        if now >= self._next_snap:
            self._next_snap = now + SNAPSHOT_PERIOD_S
            self._build_snapshot()

    def _physics_step(self) -> bytes:
        self.t += DT
        for e in self.escs:
            e.update(self.t)
        self._update_wind()
        torque = self._ext_torque if self.t < self._ext_torque_until else (0.0, 0.0, 0.0)
        q = self.quad
        q.step([e.fraction for e in self.escs], DT, wind=self._wind(), ext_torque=torque)
        self.max_alt = max(self.max_alt, -q.pos[2])
        regs = self.imu.sample(q.w, q.specific_force, q.rpm, q.rpm_max_nominal(), DT)
        pin_mv = q.voltage / self.cfg['BATT_DIVIDER'] * 1000.0 + self.rng.gauss(0, 3)
        frame = hp.imu_frame(int(self.t * 1e6), self.sent_seq, regs, pin_mv)
        if self.baro_enabled and self.sent_seq % BARO_EVERY == 0:
            d1, d2 = self.baro.sample(-q.pos[2], DT * BARO_EVERY)
            frame += hp.baro_frame(self.baro.prom, d1, d2)
        self.sent_seq = (self.sent_seq + 1) & 0xFFFF
        if self.metric and self.metric.update(self.t, math.degrees(q.w[self.metric.axis]),
                                              q.euler_deg()[self.metric.axis]):
            self.metrics.append(self.metric.result)
            self._log('[sim] respuesta %(axis)s: %(settle_ms)d ms, %(oscillations)d oscilaciones, '
                      'desvio max %(peak_deg).1f grados' % self.metric.result)
            self.metric = None
        return frame

    def _receive(self, now: float) -> None:
        frames, lines = self.parser.feed(self.transport.read())
        for ftype, payload in frames:
            if ftype == hp.HIL_MOTOR and len(payload) == hp.MOTOR_FMT.size:
                seq, dshot = hp.decode_motor(payload)
                for esc, f in zip(self.escs, dshot):
                    esc.on_frame(f, self.t)
                # Solo cuenta si confirma una muestra enviada y aun pendiente: el
                # firmware tambien manda "parado" mientras espera (seq viejo).
                outstanding = (self.sent_seq - self.acked_seq) & 0xFFFF
                advance = (seq + 1 - self.acked_seq) & 0xFFFF
                if 0 < advance <= outstanding:
                    self.acked_seq = (seq + 1) & 0xFFFF
                    self.last_ack_wall = now
                self.last_motor_wall = now
                self.fc_alive = True
                self.fc_frames += 1
            elif ftype == hp.HIL_DEBUG and len(payload) == hp.DEBUG_FMT.size:
                self.debug = hp.decode_debug(payload)
                self._record_sample()
        for line in lines:
            self._on_line(line)

    def _on_line(self, line: str) -> None:
        m = _PID_LINE.match(line)
        if m:
            self.gains[m.group(1)] = [float(v) for v in m.groups()[1:]]
        m = _ANGLE_LINE.match(line)
        if m:
            self.gains['angle'] = float(m.group(1))
        m = _ALT_LINE.match(line)
        if m:
            self.gains['alt'] = [float(v) for v in m.groups()]
        if line.startswith('[cal] listo'):
            self.calibrated = True
        self._log(line)

    def _ask_gains(self, now: float) -> None:
        if self.fc_alive and 'angle' not in self.gains and now - self._gains_asked_wall > 1.0:
            self._gains_asked_wall = now
            self.transport.write(hp.line_frame('pid'))

    def _log(self, line: str) -> None:
        with self.lock:
            self.log.append(line)
            self.log_index += 1

    # ---------------------------------------------------------------- viento
    def _update_wind(self) -> None:
        if self.turbulence > 0:
            a = DT / 1.5
            for k in range(2):
                self._turb[k] += (-self._turb[k]) * a + self.rng.gauss(0, self.turbulence) * math.sqrt(DT) * 1.2
        for k in range(3):
            self.gust[k] *= (1.0 - DT / 0.8)

    def _wind(self):
        return tuple(self.wind_base[k] + self._turb[k] + self.gust[k] for k in range(3))

    # ---------------------------------------------------------------- comandos
    def _handle_commands(self) -> None:
        while True:
            try:
                cmd = self.commands.get_nowait()
            except queue.Empty:
                return
            try:
                self._apply(cmd)
            except (KeyError, ValueError, TypeError) as e:
                self._log('[sim] comando invalido %r: %s' % (cmd, e))

    def _apply(self, cmd: dict) -> None:
        kind = cmd['cmd']
        if kind == 'rc':
            for k in ('throttle', 'roll', 'pitch', 'yaw'):
                self.rc[k] = float(cmd[k])
            self.rc['arm'] = bool(cmd['arm'])
            self.rc['angle'] = bool(cmd['angle'])
            self.rc['alt'] = bool(cmd.get('alt', False))
        elif kind == 'console':
            line = str(cmd['line']).strip()[:63]
            if line:
                self._log('> ' + line)
                self.transport.write(hp.line_frame(line))
        elif kind == 'reset':
            self.quad.reset()
            self.max_alt = 0.0
            self.gust = [0.0, 0.0, 0.0]
            self._log('[sim] dron de vuelta en el suelo')
        elif kind == 'reset_fc':
            self._log('[sim] reiniciando el controlador...')
            self.transport.reset_target()
            self.calibrated = False
            self.gains = {}
        elif kind == 'kick':
            axis = AXES.index(cmd['axis'])
            dps = float(cmd.get('dps', 300))
            if self.quad.grounded:
                self._log('[sim] el golpe solo tiene sentido en el aire')
                return
            self.quad.w[axis] += math.radians(dps)
            self.metric = StepMetric(axis, self.t)
            self._log('[sim] golpe de %.0f dps en %s' % (dps, cmd['axis']))
        elif kind == 'gust':
            ang = self.rng.uniform(0, 2 * math.pi)
            s = float(cmd.get('speed', 6))
            self.gust = [s * math.cos(ang), s * math.sin(ang), self.rng.uniform(-1, 1)]
            axis = self.rng.randrange(2)
            self._ext_torque = [0.0, 0.0, 0.0]
            self._ext_torque[axis] = self.rng.choice((-1, 1)) * 0.05
            self._ext_torque_until = self.t + 0.15
            self._log('[sim] rafaga de %.0f m/s' % s)
        elif kind == 'wind':
            s = float(cmd['speed'])
            d = math.radians(float(cmd.get('dir', 0)))
            self.wind_base = [s * math.cos(d), s * math.sin(d), 0.0]
            self.turbulence = float(cmd.get('turbulence', self.turbulence))
        elif kind == 'baro':
            self.baro_enabled = bool(cmd['on'])
            self._log('[sim] barometro ' + ('conectado' if self.baro_enabled else 'DESCONECTADO'))
        elif kind == 'vibration':
            self.imu.vibration = max(0.0, float(cmd['level']))
        elif kind == 'record':
            if cmd.get('on'):
                self._start_recording()
            else:
                self._stop_recording()
        else:
            raise ValueError('desconocido')

    # ---------------------------------------------------------------- grabacion
    def _start_recording(self) -> None:
        self._stop_recording()
        os.makedirs(LOG_DIR, exist_ok=True)
        name = time.strftime('vuelo_%Y%m%d_%H%M%S.csv')
        self.recording_path = os.path.normpath(os.path.join(LOG_DIR, name))
        self._rec_file = open(self.recording_path, 'w', newline='', encoding='utf-8')
        self._rec_writer = csv.writer(self._rec_file)
        self._rec_writer.writerow(SERIES_COLUMNS)
        self._log('[sim] grabando en ' + self.recording_path)

    def _stop_recording(self) -> None:
        if self._rec_file:
            self._rec_file.close()
            self._log('[sim] grabacion guardada: ' + self.recording_path)
        self._rec_file = None
        self._rec_writer = None

    def _record_sample(self) -> None:
        d = self.debug
        q = self.quad
        r, p, y = (math.degrees(a) for a in quat_to_euler(q.q))
        row = (round(self.t, 4),
               *(round(v, 2) for v in d['rate_sp']),
               *(round(v, 2) for v in d['gyro_f']),
               *(round(math.degrees(v), 2) for v in q.w),
               round(d['att'][0], 2), round(d['att'][1], 2), round(r, 2), round(p, 2),
               *(round(e.fraction, 3) for e in self.escs),
               round(-q.pos[2], 3),
               *(round(v, 4) for v in d['pid']),
               round(d['alt'][0], 3), round(d['alt'][2], 3))
        with self.lock:
            self.series.append(row)
            self.series_index += 1
        if self._rec_writer:
            self._rec_writer.writerow(row + (round(y, 2), round(q.voltage, 3), d['state']))

    # ---------------------------------------------------------------- estado
    def _build_snapshot(self) -> None:
        q = self.quad
        d = self.debug
        snap = {
            'mode': self.mode,
            'transport': self.transport.description,
            't': round(self.t, 3),
            'rt': round(self.realtime_factor, 2),
            'fc_alive': self.fc_alive,
            'calibrated': self.calibrated,
            'pos': [round(v, 3) for v in q.pos],
            'vel': [round(v, 3) for v in q.vel],
            'quat': [round(v, 5) for v in q.q],
            'euler': [round(v, 2) for v in q.euler_deg()],
            'rpm': [round(v) for v in q.rpm],
            'rpm_max': round(q.rpm_max_nominal()),
            'esc': [{'armed': e.armed, 'frac': round(e.fraction, 3), 'crc': e.crc_errors} for e in self.escs],
            'grounded': q.grounded, 'crashed': q.crashed, 'crash_reason': q.crash_reason,
            'batt': {'v': round(q.voltage, 2), 'a': round(q.current_a, 1),
                     'mah': round(q.consumed_mah), 'cells': q.p.cells},
            'hover': round(q.hover_fraction(), 3),
            'alt_max': round(self.max_alt, 2),
            'wind': [round(v, 2) for v in self._wind()],
            'vibration': self.imu.vibration,
            'gains': self.gains,
            'limits': {a: self.cfg['PID_' + a.upper()][4:6] for a in AXES},
            'rc_local': self.rc,
            'metrics': self.metrics[-6:],
            'recording': self._rec_file is not None,
            'crc_errors': self.parser.crc_errors,
            'baro_enabled': self.baro_enabled,
            'fc': None,
        }
        if d:
            snap['fc'] = {
                'state': hp.STATE_NAMES.get(d['state'], '?'),
                'block': hp.BLOCK_NAMES.get(d['block'], '?'),
                'att': [round(v, 2) for v in d['att']],
                'rate_sp': [round(v, 1) for v in d['rate_sp']],
                'gyro_f': [round(v, 1) for v in d['gyro_f']],
                'pid': [round(v, 4) for v in d['pid']],
                'rc': [round(v, 3) for v in d['rc']],
                'arm': bool(d['rc_flags'] & hp.RC_FLAG_ARM),
                'angle': bool(d['rc_flags'] & hp.RC_FLAG_ANGLE),
                'loop_us': d['loop_us'],
                'alt_on': bool(d['rc_flags'] & hp.RC_FLAG_ALT),
                'alt': {
                    'h': round(d['alt'][0], 2), 'vz': round(d['alt'][1], 2),
                    'target': round(d['alt'][2], 2), 'thr': round(d['alt'][3], 3),
                    'active': bool(d['alt_flags'] & hp.ALT_ACTIVE),
                    'flying': bool(d['alt_flags'] & hp.ALT_FLYING),
                    'baro_ok': bool(d['alt_flags'] & hp.ALT_BARO_OK),
                    'holding': bool(d['alt_flags'] & hp.ALT_HOLDING),
                },
            }
        with self.lock:
            self.snapshot = snap


SERIES_COLUMNS = (
    't', 'sp_roll', 'sp_pitch', 'sp_yaw', 'gyro_roll', 'gyro_pitch', 'gyro_yaw',
    'real_roll_rate', 'real_pitch_rate', 'real_yaw_rate',
    'est_roll', 'est_pitch', 'real_roll', 'real_pitch',
    'm1', 'm2', 'm3', 'm4', 'alt', 'pid_roll', 'pid_pitch', 'pid_yaw',
    'alt_est', 'alt_target', 'real_yaw', 'vbat', 'state')
