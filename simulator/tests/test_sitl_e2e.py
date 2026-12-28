"""Lazo completo: fisica + IMU simulado + controlador real (SITL) + ESC simulados."""
import pytest

from sim.runner import Runner, StepMetric
from sim.transport import SitlTransport, build_sitl


@pytest.fixture(scope='module')
def runner():
    try:
        build_sitl()
    except RuntimeError as e:
        pytest.skip(str(e))
    r = Runner(SitlTransport(), realtime=False, seed=3)
    yield r
    r.transport.close()


def test_calibrates_arms_and_flies(runner):
    r = runner
    r.run_for(1.5)
    assert r.calibrated and r.fc_alive
    assert r.gains['roll'][0] == pytest.approx(r.cfg['PID_ROLL'][0])

    r.rc.update(arm=True, angle=True)
    r.run_for(0.5)
    assert r.debug['state'] == 1
    assert all(e.armed for e in r.escs)

    r.rc['throttle'] = 0.6
    r.run_for(1.0)
    assert -r.quad.pos[2] > 1.0

    # Modo angulo: 0.44 de stick = ~20 grados de roll a la derecha.
    r.rc['throttle'] = 0.35
    r.rc['roll'] = 0.44
    r.run_for(0.6)
    roll = r.quad.euler_deg()[0]
    assert 10 < roll < 35
    r.rc['roll'] = 0.0
    r.run_for(1.5)
    assert abs(r.quad.euler_deg()[0]) < 6
    assert not r.quad.crashed


def test_kick_is_measured(runner):
    r = runner
    r.command({'cmd': 'kick', 'axis': 'pitch', 'dps': 300})
    r.run_for(2.0)
    m = r.metrics[-1]
    assert m['axis'] == 'pitch' and m['settled']
    assert m['settle_ms'] < 1000


def test_live_pid_command_reaches_controller(runner):
    r = runner
    r.command({'cmd': 'console', 'line': 'pid roll 0.0012 0.012 0.000012'})
    r.run_for(0.1)
    assert r.gains['roll'][0] == pytest.approx(0.0012)
    r.command({'cmd': 'console', 'line': 'pid roll 5 0 0'})  # fuera de rango: rechazado
    r.run_for(0.1)
    assert r.gains['roll'][0] == pytest.approx(0.0012)
    assert any('fuera de rango' in line for line in r.log)


def test_disarm_stops_motors(runner):
    r = runner
    r.rc.update(arm=False)
    r.run_for(0.2)
    assert r.debug['state'] == 0
    assert all(e.fraction == 0 for e in r.escs)


def test_step_metric_detects_oscillation():
    m = StepMetric(0, 0.0)
    t, done = 0.0, False
    while not done:
        t += 0.001
        rate = 100 * (1 if int(t * 10) % 2 == 0 else -1) if t < 0.8 else 0.0
        done = m.update(t, rate, 0.0)
    assert m.result['settled'] and m.result['oscillations'] >= 3


def test_altitude_hold_with_simulated_barometer():
    try:
        build_sitl()
    except RuntimeError as e:
        pytest.skip(str(e))
    r = Runner(SitlTransport(), realtime=False, seed=5)
    try:
        r.run_for(1.5)
        # Modo altura: el stick en el centro (resorte) y armar.
        r.rc.update(throttle=0.5, arm=True, angle=True, alt=True)
        r.run_for(0.5)
        assert r.debug['state'] == 1
        assert r.quad.grounded                     # centro = quedarse (en el suelo)
        r.rc['throttle'] = 0.9                     # subir
        r.run_for(2.5)
        assert -r.quad.pos[2] > 2.0
        r.rc['throttle'] = 0.5                     # soltar: se queda a esa altura
        r.run_for(1.5)
        h0 = -r.quad.pos[2]
        r.run_for(4.0)
        assert abs(-r.quad.pos[2] - h0) < 0.5
        assert abs(r.quad.vel[2]) < 0.3
        assert abs(r.debug['alt'][0] - (-r.quad.pos[2])) < 0.5   # la estimacion sigue a la real
        # Se pierde el mando: baja solo y desarma al tocar suelo.
        r.mode = 'hil'                             # el runner deja de mandar el mando
        r.run_for(1.0)
        assert r.debug['state'] == 2               # FAILSAFE
        r.run_for(15.0)
        assert r.debug['state'] == 0
        assert r.quad.grounded and not r.quad.crashed
    finally:
        r.transport.close()
