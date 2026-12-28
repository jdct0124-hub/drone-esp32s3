"""Comandos del runner y servidor web, con un controlador falso (sin SITL)."""
import json
import os
import threading
import urllib.request

import pytest

from sim import hil_proto as hp
from sim import runner as runner_mod
from sim.runner import Runner
from sim.server import make_server


class FakeFc:
    """Responde cada muestra del IMU con motores parados, como el FC desarmado."""

    name = 'sitl'
    description = 'falso'

    def __init__(self, respond=True):
        self.parser = hp.Parser()
        self.out = bytearray()
        self.respond = respond
        self.lines = []
        self.rc_frames = 0
        self.resets = 0

    def write(self, data):
        frames, _ = self.parser.feed(data)
        for ftype, payload in frames:
            if ftype == hp.HIL_IMU and self.respond:
                seq = hp.IMU_FMT.unpack(payload)[1]
                self.out += hp.frame(hp.HIL_MOTOR, hp.MOTOR_FMT.pack(seq, *[hp.dshot_frame(0)] * 4))
                if seq % 4 == 0:
                    vals = [seq, 0, 0] + [0.0] * 16 + [0, 100] + [0.0] * 4 + [0]
                    self.out += hp.frame(hp.HIL_DEBUG, hp.DEBUG_FMT.pack(*vals))
            elif ftype == hp.HIL_LINE:
                line = payload.decode()
                self.lines.append(line)
                if line == 'pid':
                    self.out += b'pid roll 0.001 0.01 1e-05 0\npid angle 4\npid alt 1.2 0.12 0.1\n'
            elif ftype == hp.HIL_RC:
                self.rc_frames += 1

    def read(self):
        data = bytes(self.out)
        self.out.clear()
        return data

    def reset_target(self):
        self.resets += 1

    def close(self):
        pass


def make_runner(**kw):
    return Runner(FakeFc(**kw), realtime=False, seed=1)


def test_runner_keeps_lockstep_and_sends_rc():
    r = make_runner()
    r.run_for(0.5)
    assert r.fc_alive
    assert r.transport.rc_frames >= 45       # ~100 Hz
    assert all(e.armed for e in r.escs)      # recibieron "parado" 300 ms
    assert len(r.series) > 100


def test_runner_free_runs_when_controller_is_silent(monkeypatch):
    monkeypatch.setattr(runner_mod, 'FC_TIMEOUT_S', 0.0)
    r = make_runner(respond=False)
    r.run_for(0.2)
    assert not r.fc_alive
    assert r.t >= 0.2


def test_commands_change_the_world(tmp_path, monkeypatch):
    monkeypatch.setattr(runner_mod, 'LOG_DIR', str(tmp_path))
    r = make_runner()
    r.run_for(0.1)
    for cmd in (
        {'cmd': 'wind', 'speed': 5, 'dir': 90, 'turbulence': 1},
        {'cmd': 'vibration', 'level': 2},
        {'cmd': 'gust', 'speed': 6},
        {'cmd': 'console', 'line': 'status'},
        {'cmd': 'rc', 'throttle': 0.3, 'roll': 0, 'pitch': 0, 'yaw': 0, 'arm': True, 'angle': False},
        {'cmd': 'kick', 'axis': 'roll'},          # en el suelo: se ignora
        {'cmd': 'record', 'on': True},
        {'cmd': 'nada'},
        {'cmd': 'wind'},                          # falta speed
    ):
        r.command(cmd)
    r.run_for(0.2)
    assert r.wind_base[1] == pytest.approx(5.0)
    assert r.imu.vibration == 2
    assert 'status' in r.transport.lines
    assert r.rc['throttle'] == 0.3 and r.rc['angle'] is False
    assert r.metric is None
    assert sum('comando invalido' in line for line in r.log) == 2
    r.command({'cmd': 'record', 'on': False})
    r.command({'cmd': 'reset'})
    r.command({'cmd': 'reset_fc'})
    r.run_for(0.05)
    assert r.transport.resets == 1
    files = os.listdir(tmp_path)
    assert len(files) == 1
    with open(tmp_path / files[0], encoding='utf-8') as f:
        header = f.readline().strip().split(',')
        assert header[:2] == ['t', 'sp_roll'] and len(f.readlines()) > 10


def test_gains_are_requested_and_parsed():
    r = make_runner()
    r.run_for(0.2)
    assert r.gains['roll'] == [0.001, 0.01, 1e-05, 0.0]
    assert r.gains['angle'] == 4.0
    assert r.gains['alt'] == [1.2, 0.12, 0.1]


def test_server_serves_page_events_and_commands():
    r = make_runner()
    r.start()
    server = make_server(r, port=0)
    port = server.server_address[1]
    threading.Thread(target=server.serve_forever, daemon=True).start()
    base = 'http://127.0.0.1:%d' % port
    try:
        page = urllib.request.urlopen(base + '/').read().decode()
        assert 'Simulador del dron' in page
        with pytest.raises(urllib.error.HTTPError):
            urllib.request.urlopen(base + '/../sim/runner.py')
        with pytest.raises(urllib.error.HTTPError):
            urllib.request.urlopen(urllib.request.Request(base + '/cmd', b'no es json'))

        req = urllib.request.Request(base + '/cmd', json.dumps({'cmd': 'vibration', 'level': 0}).encode(),
                                     {'Content-Type': 'application/json'})
        assert json.loads(urllib.request.urlopen(req).read())['ok']

        ev = urllib.request.urlopen(base + '/events?s=0&l=0', timeout=5)
        line = ev.readline().decode()
        ev.close()
        snap = json.loads(line[len('data: '):])
        assert snap['mode'] == 'sitl' and 'series' in snap and 'pos' in snap
    finally:
        server.shutdown()
        server.server_close()
        r.stop()
    assert r.imu.vibration == 0


class StaleEchoFc(FakeFc):
    """Como el firmware real: antes de la primera muestra manda "parado" con seq 0."""

    def read(self):
        if not self.out:
            self.out += hp.frame(hp.HIL_MOTOR, hp.MOTOR_FMT.pack(0, *[hp.dshot_frame(0)] * 4))
        return super().read()


def test_stale_motor_frames_do_not_block_flow_control():
    r = Runner(StaleEchoFc(), realtime=False, seed=1)
    r.run_for(0.3)
    assert r.t >= 0.3
    assert r.fc_alive
