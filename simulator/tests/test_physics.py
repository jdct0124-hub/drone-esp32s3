"""Signos y equilibrios de la fisica: deben coincidir con el mezclador del firmware."""
import math

import pytest

from sim.physics import G, Quad, cell_ocv, quat_to_euler

DT = 0.001


def spin_up(q, cmd, seconds):
    for _ in range(int(seconds / DT)):
        q.step(cmd, DT)


def airborne_quad():
    q = Quad()
    q.pos[2] = -10.0  # 10 m de altura
    q.grounded = False
    return q


def test_rests_on_ground_and_accelerometer_reads_minus_1g():
    q = Quad()
    spin_up(q, [0.1] * 4, 0.5)
    assert q.grounded and q.pos[2] == 0.0
    assert q.specific_force[2] == pytest.approx(-G, abs=1e-6)


def test_hover_fraction_holds_altitude():
    q = airborne_quad()
    q.vel = [0.0, 0.0, 0.0]
    h = q.hover_fraction()
    spin_up(q, [h] * 4, 0.3)  # los motores llegan a su rpm
    q.vel = [0.0, 0.0, 0.0]
    z0 = q.pos[2]
    spin_up(q, [q.hover_fraction()] * 4, 1.0)
    assert abs(q.pos[2] - z0) < 0.15


def test_full_throttle_climbs():
    q = Quad()
    spin_up(q, [1.0] * 4, 1.0)
    assert q.pos[2] < -2.0 and not q.grounded


@pytest.mark.parametrize('motors,axis,sign', [
    ((2, 3), 0, +1),   # M3+M4 (izquierda) empujan -> roll a la derecha (+)
    ((0, 1), 0, -1),
    ((1, 3), 1, +1),   # M2+M4 (delante) -> nariz arriba (pitch +)
    ((0, 2), 1, -1),
    ((1, 2), 2, +1),   # M2+M3 (CCW) -> par de reaccion horario: yaw +
    ((0, 3), 2, -1),
])
def test_torque_signs_match_betaflight_mixer(motors, axis, sign):
    q = airborne_quad()
    cmd = [0.3] * 4
    for m in motors:
        cmd[m] = 0.5
    spin_up(q, cmd, 0.05)
    assert math.copysign(1, q.w[axis]) == sign
    others = [abs(q.w[k]) for k in range(3) if k != axis]
    assert max(others) < abs(q.w[axis]) * 0.05


def test_rolling_right_tilts_right_and_accelerates_east():
    q = airborne_quad()
    q.w[0] = math.radians(90)
    for _ in range(200):
        q.step([q.hover_fraction()] * 4, DT)
    roll, _, _ = quat_to_euler(q.q)
    assert math.degrees(roll) > 10
    spin_up(q, [q.hover_fraction()] * 4, 0.5)
    assert q.vel[1] > 0.5  # hacia el este (derecha si mira al norte)


def test_hard_landing_crashes_and_stops_motors():
    q = airborne_quad()
    q.pos[2] = -0.001
    q.vel[2] = 5.0
    q.step([0.5] * 4, DT)
    assert q.crashed and 'impacto' in q.crash_reason
    spin_up(q, [1.0] * 4, 0.2)
    assert max(q.rpm) < 1.0


def test_battery_sags_under_load_and_drains():
    q = Quad()
    v0 = q.voltage
    spin_up(q, [0.8] * 4, 1.0)
    assert q.current_a > 20
    assert q.voltage < v0 - 1.0
    assert q.consumed_mah > 5
    assert cell_ocv(1.0) == pytest.approx(4.2) and cell_ocv(0.0) == pytest.approx(3.3)


def test_reset_restores_initial_state():
    q = Quad()
    spin_up(q, [1.0] * 4, 0.5)
    q.reset()
    assert q.grounded and q.pos == [0.0, 0.0, 0.0] and q.consumed_mah == 0.0
