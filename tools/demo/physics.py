"""Banquet demo: rigid-body + reaction-wheel truth physics.

Purpose:  Propagate the true attitude, body rate and wheel speeds so the demo
          satellite actually turns when the control code commands it.
Inputs:   Per-wheel torques from ``control/wheel_allocation.allocate_wheel_torque``
          [N*m], time step [s]. Mass properties passed in by the demo loop.
Outputs:  True ``q`` (inertial -> body), ``omega_body`` [rad/s], wheel speeds [rad/s].
Status:   [NEW] demo-only, not flight code
Port from: equations follow legacy/Simulator/EOMs.py (ported reference copy in
           cloversat/sim/dynamics.py). That code can't be called directly: it
           reads disabled ``params`` globals and uses the textbook body -> inertial
           quaternion direction.

Model:
    Wheel speeds:  Omega_dot_i = -tau_i / J_w
                   (tau_i is the torque wheel i puts on the body; the motor
                   spins the wheel the opposite way)
    Body:          I omega_dot = W tau - omega x (I omega + W J_w Omega)
    Attitude:      q_dot = -1/2 [0, omega] * q
                   (minus sign because our q maps inertial -> body, the
                   conjugate of the textbook attitude)

External torque: ``step`` takes an optional body torque (the magnetorquers'
``m x B``), added to the right-hand side of the body equation.

Simplifications: no disturbance torques, and the wheels' small reaction to body
acceleration is ignored (J_w is about 300x smaller than the body inertia).
A wheel at its speed limit stops taking torque that would push it further.
"""
from __future__ import annotations

import numpy as np
import numpy.typing as npt

from cloversat.datatypes.vector_types import Quat, Vec3
from cloversat.geometry.quaternion import multiply, unit
from cloversat.geometry.vector_math import cross


class DemoPhysics:
    """True state of the demo satellite, advanced with fixed-step RK4."""

    def __init__(
        self,
        inertia_body: npt.NDArray[np.float64],
        wheel_inertia: float,
        wheel_matrix: npt.NDArray[np.float64],
        wheel_max_speed: float,
        q0: Quat,
        omega0_body: Vec3 | None = None,
        wheel_speeds0: npt.NDArray[np.float64] | None = None,
    ) -> None:
        """Set mass properties and the initial state (wheels start at rest).

        Args:
            inertia_body: Body inertia tensor [kg*m^2], (3, 3).
            wheel_inertia: Spin-axis inertia of each wheel [kg*m^2].
            wheel_matrix: Spin axes as columns, (3, n).
            wheel_max_speed: Wheel speed limit [rad/s].
            q0: Initial attitude [w, x, y, z], inertial -> body.
            omega0_body: Initial body rate [rad/s]; zero if omitted.
            wheel_speeds0: Initial wheel speeds [rad/s]; at rest if omitted.
        """
        self.inertia = np.asarray(inertia_body, dtype=np.float64)
        self.inertia_inv = np.linalg.inv(self.inertia)
        self.wheel_inertia = float(wheel_inertia)
        self.wheel_matrix = np.asarray(wheel_matrix, dtype=np.float64)
        self.wheel_max_speed = float(wheel_max_speed)

        self.q = unit(np.asarray(q0, dtype=np.float64))
        self.omega_body = (
            np.zeros(3) if omega0_body is None else np.asarray(omega0_body, dtype=np.float64)
        )
        self.wheel_speeds = (
            np.zeros(self.wheel_matrix.shape[1])
            if wheel_speeds0 is None
            else np.clip(np.asarray(wheel_speeds0, dtype=np.float64), -self.wheel_max_speed, self.wheel_max_speed)
        )
        self.t = 0.0

    def wheel_momentum_body(self) -> Vec3:
        """Total wheel angular momentum, body frame [N*m*s]."""
        return self.wheel_matrix @ (self.wheel_inertia * self.wheel_speeds)

    def total_momentum_inertial(self) -> Vec3:
        """Total angular momentum (body + wheels), inertial frame [N*m*s]."""
        h_body = self.inertia @ self.omega_body + self.wheel_momentum_body()
        # q maps inertial -> body, so its conjugate maps body -> inertial.
        q_conj = np.array([self.q[0], -self.q[1], -self.q[2], -self.q[3]])
        return multiply(multiply(q_conj, np.concatenate(([0.0], h_body))), self.q)[1:]

    def _derivatives(
        self,
        q: Quat,
        omega: Vec3,
        wheel_speeds: npt.NDArray[np.float64],
        tau_wheels: npt.NDArray[np.float64],
        tau_ext: Vec3,
    ) -> tuple[Quat, Vec3, npt.NDArray[np.float64]]:
        """The model's right-hand side (reference form; ``step`` uses a plain-float copy)."""
        wheel_speeds_dot = -tau_wheels / self.wheel_inertia
        h_total = self.inertia @ omega + self.wheel_matrix @ (self.wheel_inertia * wheel_speeds)
        omega_dot = self.inertia_inv @ (self.wheel_matrix @ tau_wheels + tau_ext - cross(omega, h_total))
        q_dot = -0.5 * multiply(np.concatenate(([0.0], omega)), q)
        return q_dot, omega_dot, wheel_speeds_dot

    def step(self, tau_wheels: npt.NDArray[np.float64], dt: float, tau_ext_body: Vec3 | None = None) -> None:
        """Advance the true state by ``dt`` seconds.

        Args:
            tau_wheels: Torque each wheel puts on the body [N*m].
            dt: Step [s].
            tau_ext_body: Other torque on the body [N*m] (e.g. ``m x B``); held
                constant over the step. Zero if omitted.
        """
        ext = np.zeros(3) if tau_ext_body is None else np.asarray(tau_ext_body, dtype=np.float64)
        tau = np.array(tau_wheels, dtype=np.float64)
        if tau.shape != self.wheel_speeds.shape:
            raise ValueError("tau_wheels must have one entry per wheel")

        # Speed limit: tau > 0 slows the wheel down (Omega_dot = -tau / J_w), so a
        # wheel at +max only accepts tau >= 0 and a wheel at -max only tau <= 0.
        at_max = self.wheel_speeds >= self.wheel_max_speed
        at_min = self.wheel_speeds <= -self.wheel_max_speed
        tau[(at_max & (tau < 0.0)) | (at_min & (tau > 0.0))] = 0.0

        # RK4 in plain floats: same equations as _derivatives, but numpy's
        # per-call cost on 3- and 4-element arrays dominated the whole tick.
        I = self.inertia.tolist()
        Ii = self.inertia_inv.tolist()
        W = self.wheel_matrix.tolist()
        jw = self.wheel_inertia
        n = len(W[0])
        tau_l = tau.tolist()
        ex, ey, ez = ext.tolist()
        # Wheel torque on the body plus the external torque: constant over the step.
        bx = sum(W[0][k] * tau_l[k] for k in range(n)) + ex
        by = sum(W[1][k] * tau_l[k] for k in range(n)) + ey
        bz = sum(W[2][k] * tau_l[k] for k in range(n)) + ez
        s_dot = [-t / jw for t in tau_l]

        def deriv(q, w, s):
            wx, wy, wz = w
            hw = [jw * v for v in s]
            hx = I[0][0] * wx + I[0][1] * wy + I[0][2] * wz + sum(W[0][k] * hw[k] for k in range(n))
            hy = I[1][0] * wx + I[1][1] * wy + I[1][2] * wz + sum(W[1][k] * hw[k] for k in range(n))
            hz = I[2][0] * wx + I[2][1] * wy + I[2][2] * wz + sum(W[2][k] * hw[k] for k in range(n))
            rx = bx - (wy * hz - wz * hy)
            ry = by - (wz * hx - wx * hz)
            rz = bz - (wx * hy - wy * hx)
            w_dot = [
                Ii[0][0] * rx + Ii[0][1] * ry + Ii[0][2] * rz,
                Ii[1][0] * rx + Ii[1][1] * ry + Ii[1][2] * rz,
                Ii[2][0] * rx + Ii[2][1] * ry + Ii[2][2] * rz,
            ]
            qw, qx, qy, qz = q
            # -1/2 [0, w] * q
            q_dot = [
                -0.5 * (-wx * qx - wy * qy - wz * qz),
                -0.5 * (wx * qw + wy * qz - wz * qy),
                -0.5 * (-wx * qz + wy * qw + wz * qx),
                -0.5 * (wx * qy - wy * qx + wz * qw),
            ]
            return q_dot, w_dot

        def ahead(a, d, h):
            return [x + h * y for x, y in zip(a, d)]

        q0, w0, s0 = self.q.tolist(), self.omega_body.tolist(), self.wheel_speeds.tolist()
        h = 0.5 * dt
        k1q, k1w = deriv(q0, w0, s0)
        k2q, k2w = deriv(ahead(q0, k1q, h), ahead(w0, k1w, h), ahead(s0, s_dot, h))
        k3q, k3w = deriv(ahead(q0, k2q, h), ahead(w0, k2w, h), ahead(s0, s_dot, h))
        k4q, k4w = deriv(ahead(q0, k3q, dt), ahead(w0, k3w, dt), ahead(s0, s_dot, dt))

        c = dt / 6.0
        q_new = [q0[i] + c * (k1q[i] + 2 * k2q[i] + 2 * k3q[i] + k4q[i]) for i in range(4)]
        w_new = [w0[i] + c * (k1w[i] + 2 * k2w[i] + 2 * k3w[i] + k4w[i]) for i in range(3)]
        # The wheel rates are constant over the step (torque held), so RK4 is exact: s + dt * s_dot.
        lim = self.wheel_max_speed
        s_new = [min(lim, max(-lim, s0[i] + c * 6.0 * s_dot[i])) for i in range(n)]

        self.q = unit(q_new)
        self.omega_body = np.array(w_new)
        self.wheel_speeds = np.array(s_new)
        self.t += dt
