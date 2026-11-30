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

        q, w, s = self.q, self.omega_body, self.wheel_speeds
        k1 = self._derivatives(q, w, s, tau, ext)
        k2 = self._derivatives(q + 0.5 * dt * k1[0], w + 0.5 * dt * k1[1], s + 0.5 * dt * k1[2], tau, ext)
        k3 = self._derivatives(q + 0.5 * dt * k2[0], w + 0.5 * dt * k2[1], s + 0.5 * dt * k2[2], tau, ext)
        k4 = self._derivatives(q + dt * k3[0], w + dt * k3[1], s + dt * k3[2], tau, ext)

        self.q = unit(q + dt / 6.0 * (k1[0] + 2 * k2[0] + 2 * k3[0] + k4[0]))
        self.omega_body = w + dt / 6.0 * (k1[1] + 2 * k2[1] + 2 * k3[1] + k4[1])
        self.wheel_speeds = np.clip(
            s + dt / 6.0 * (k1[2] + 2 * k2[2] + 2 * k3[2] + k4[2]),
            -self.wheel_max_speed,
            self.wheel_max_speed,
        )
        self.t += dt
