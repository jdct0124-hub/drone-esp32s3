"""Fisica de un quad 5" X: cuerpo rigido 6DOF, motores, bateria, suelo y viento.

Convenciones (las mismas del firmware):
  - Tierra NED (norte, este, abajo); cuerpo FRD (adelante, derecha, abajo).
  - q = [w, x, y, z] rota vectores del cuerpo a tierra.
  - Motores en orden Betaflight: M1 trasero der. (CW), M2 delantero der. (CCW),
    M3 trasero izq. (CCW), M4 delantero izq. (CW).
"""
import math
from dataclasses import dataclass

G = 9.80665
RHO_AIR = 1.225


@dataclass
class QuadParams:
    mass: float = 0.60                # kg, con bateria
    arm_xy: float = 0.0795            # m, |x| = |y| de cada motor (chasis 225 mm)
    inertia: tuple = (0.0030, 0.0030, 0.0055)  # kg m^2
    kv: float = 2400.0                # rpm por voltio
    cells: int = 4
    load_factor: float = 0.85         # rpm con helice / rpm en vacio
    max_thrust_n: float = 11.0        # por motor, bateria llena, a fondo
    torque_per_thrust: float = 0.013  # m: par de reaccion de la helice / empuje
    motor_tau_s: float = 0.030        # constante de tiempo del motor
    prop_diameter_m: float = 0.127    # 5"
    figure_of_merit: float = 0.55     # eficiencia de la helice
    motor_efficiency: float = 0.80
    drag_linear: float = 0.08         # N por m/s
    drag_quadratic: float = 0.025     # N por (m/s)^2
    angular_drag: float = 0.0006      # N m por rad/s
    capacity_mah: float = 1300.0
    pack_resistance: float = 0.060    # ohm (4S con cables)
    idle_current_a: float = 0.4       # electronica
    crash_speed: float = 3.0          # m/s de impacto que rompe algo
    crash_tilt_deg: float = 70.0


# Posiciones (x, y) en FRD y sentido del par de reaccion en yaw.
# Una helice CW empuja el cuerpo en sentido CCW visto desde arriba = yaw negativo.
_MOTOR_XY = ((-1, 1), (1, 1), (-1, -1), (1, -1))
_SPIN = (-1.0, 1.0, 1.0, -1.0)

# Voltaje de circuito abierto de una celda LiPo segun su carga.
_OCV = ((0.0, 3.30), (0.05, 3.55), (0.15, 3.68), (0.3, 3.75), (0.5, 3.82),
        (0.7, 3.92), (0.85, 4.02), (1.0, 4.20))


def cell_ocv(soc):
    soc = max(0.0, min(1.0, soc))
    for (s0, v0), (s1, v1) in zip(_OCV, _OCV[1:]):
        if soc <= s1:
            return v0 + (v1 - v0) * (soc - s0) / (s1 - s0)
    return _OCV[-1][1]


def quat_to_matrix(q):
    """Matriz 3x3 cuerpo -> tierra."""
    w, x, y, z = q
    return (
        (1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)),
        (2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)),
        (2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)),
    )


def quat_to_euler(q):
    """(roll, pitch, yaw) en radianes, misma convencion que Mahony del firmware."""
    w, x, y, z = q
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch, yaw


def quat_from_yaw(yaw):
    return [math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)]


def tilt_deg(q):
    """Angulo entre el eje z del cuerpo y la vertical."""
    w, x, y, z = q
    return math.degrees(math.acos(max(-1.0, min(1.0, 1 - 2 * (x * x + y * y)))))


class Quad:
    def __init__(self, params=None):
        self.p = params or QuadParams()
        p = self.p
        rpm_max = p.kv * 4.2 * p.cells * p.load_factor
        self.k_thrust = p.max_thrust_n / (rpm_max * rpm_max)
        self.disk_area = math.pi * (p.prop_diameter_m / 2) ** 2
        self.reset()

    def reset(self, yaw_deg=0.0):
        self.pos = [0.0, 0.0, 0.0]      # NED, m (z = 0 es el suelo)
        self.vel = [0.0, 0.0, 0.0]
        self.q = quat_from_yaw(math.radians(yaw_deg))
        self.w = [0.0, 0.0, 0.0]        # rad/s, cuerpo
        self.rpm = [0.0, 0.0, 0.0, 0.0]
        self.thrust = [0.0, 0.0, 0.0, 0.0]
        self.specific_force = [0.0, 0.0, -G]  # lo que mide el acelerometro (cuerpo)
        self.consumed_mah = 0.0
        self.current_a = 0.0
        self.voltage = self.p.cells * 4.2
        self.grounded = True
        self.crashed = False
        self.crash_reason = ''
        self.max_rpm_seen = 0.0

    # ------------------------------------------------------------ bateria
    def soc(self):
        return max(0.0, 1.0 - self.consumed_mah / self.p.capacity_mah)

    def _update_battery(self, dt):
        p = self.p
        power = 0.0
        for t in self.thrust:
            if t > 0:
                ideal = t ** 1.5 / math.sqrt(2 * RHO_AIR * self.disk_area)
                power += ideal / p.figure_of_merit / p.motor_efficiency
        ocv = p.cells * cell_ocv(self.soc())
        v = max(ocv - self.current_a * p.pack_resistance, 1.0)
        self.current_a = power / v + p.idle_current_a
        self.voltage = ocv - self.current_a * p.pack_resistance
        self.consumed_mah += self.current_a * dt / 3.6

    # ------------------------------------------------------------ motores
    def _update_motors(self, cmd, dt):
        p = self.p
        rpm_per_unit = p.kv * self.voltage * p.load_factor
        a = min(1.0, dt / p.motor_tau_s)
        for i in range(4):
            target = 0.0 if self.crashed else max(0.0, min(1.0, cmd[i])) * rpm_per_unit
            self.rpm[i] += (target - self.rpm[i]) * a
            self.thrust[i] = self.k_thrust * self.rpm[i] * self.rpm[i]
        self.max_rpm_seen = max(self.max_rpm_seen, max(self.rpm))

    # ------------------------------------------------------------ paso
    def step(self, cmd, dt, wind=(0.0, 0.0, 0.0), ext_torque=(0.0, 0.0, 0.0)):
        """cmd: fraccion 0..1 por motor (lo que decodifico el ESC)."""
        p = self.p
        self._update_battery(dt)
        self._update_motors(cmd, dt)
        if self.crashed:
            self.specific_force = self._rest_specific_force()
            return

        T = self.thrust
        a = p.arm_xy
        tau = [0.0, 0.0, 0.0]
        for i, (sx, sy) in enumerate(_MOTOR_XY):
            # r x F con F = (0, 0, -T): (-y T, x T, 0)
            tau[0] += -sy * a * T[i]
            tau[1] += sx * a * T[i]
            tau[2] += _SPIN[i] * p.torque_per_thrust * T[i]
        I = p.inertia
        w = self.w
        # Efecto giroscopico del cuerpo: w x (I w)
        Iw = (I[0] * w[0], I[1] * w[1], I[2] * w[2])
        gyro = (w[1] * Iw[2] - w[2] * Iw[1], w[2] * Iw[0] - w[0] * Iw[2], w[0] * Iw[1] - w[1] * Iw[0])
        for k in range(3):
            torque = tau[k] + ext_torque[k] - gyro[k] - p.angular_drag * w[k]
            w[k] += torque / I[k] * dt

        R = quat_to_matrix(self.q)
        total_thrust = sum(T)
        # Fuerzas en tierra: empuje (eje -z del cuerpo) + arrastre + gravedad.
        f = [-R[0][2] * total_thrust, -R[1][2] * total_thrust, -R[2][2] * total_thrust]
        air = [self.vel[k] - wind[k] for k in range(3)]
        speed = math.sqrt(air[0] ** 2 + air[1] ** 2 + air[2] ** 2)
        drag = p.drag_linear + p.drag_quadratic * speed
        acc = [(f[k] - drag * air[k]) / p.mass for k in range(3)]
        acc[2] += G

        vel_old = list(self.vel)
        for k in range(3):
            self.vel[k] += acc[k] * dt
            self.pos[k] += self.vel[k] * dt
        self._integrate_attitude(dt)
        self._ground_contact(acc)

        # Acelerometro = aceleracion real - gravedad, en ejes del cuerpo.
        real_acc = [(self.vel[k] - vel_old[k]) / dt for k in range(3)]
        sf_earth = (real_acc[0], real_acc[1], real_acc[2] - G)
        R = quat_to_matrix(self.q)
        self.specific_force = [sum(R[r][c] * sf_earth[r] for r in range(3)) for c in range(3)]

    def _integrate_attitude(self, dt):
        q = self.q
        gx, gy, gz = self.w
        h = 0.5 * dt
        q0, q1, q2, q3 = q
        q[0] = q0 + h * (-q1 * gx - q2 * gy - q3 * gz)
        q[1] = q1 + h * (q0 * gx + q2 * gz - q3 * gy)
        q[2] = q2 + h * (q0 * gy - q1 * gz + q3 * gx)
        q[3] = q3 + h * (q0 * gz + q1 * gy - q2 * gx)
        n = math.sqrt(sum(c * c for c in q))
        for i in range(4):
            q[i] /= n

    def _ground_contact(self, acc):
        if self.pos[2] < 0.0:
            self.grounded = False
            return
        impact = self.vel[2]
        tilt = tilt_deg(self.q)
        if not self.grounded and (impact > self.p.crash_speed or tilt > self.p.crash_tilt_deg):
            self.crashed = True
            self.crash_reason = ('impacto a %.1f m/s' % impact if impact > self.p.crash_speed
                                 else 'aterrizo inclinado %.0f grados' % tilt)
        # Apoyado en las patas: nivelado, quieto, salvo que el empuje lo levante.
        self.pos[2] = 0.0
        self.vel = [0.0, 0.0, min(0.0, self.vel[2])]
        _, _, yaw = quat_to_euler(self.q)
        self.q = quat_from_yaw(yaw)
        self.w = [0.0, 0.0, 0.0]
        self.grounded = True

    def _rest_specific_force(self):
        return [0.0, 0.0, -G]

    # ------------------------------------------------------------ utilidades
    def euler_deg(self):
        return tuple(math.degrees(a) for a in quat_to_euler(self.q))

    def rpm_max_nominal(self):
        return self.p.kv * 4.2 * self.p.cells * self.p.load_factor

    def hover_fraction(self):
        """Fraccion de motor que sostiene el peso con la bateria actual."""
        t_each = self.p.mass * G / 4
        rpm = math.sqrt(t_each / self.k_thrust)
        return rpm / (self.p.kv * self.voltage * self.p.load_factor)
