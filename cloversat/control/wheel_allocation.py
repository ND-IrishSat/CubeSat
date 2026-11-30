"""Wheel torque allocation.

Purpose:  Map a body torque request onto per-wheel commands using the wheel
          matrix from params (3- or 4-wheel), then clamp to wheel limits.
Inputs:   ``tau_body`` [N*m], wheel matrix W (3 x n, spin axes as columns),
          per-wheel torque limits.
Outputs:  Per-wheel torque commands [N*m], shape (n,).
Status:   [MODIFIED]
Port from: legacy/Controllers/PID_controller.py (``PIDController.torque_to_pwm``)

Allocation: tau_wheels = pinv(W) @ tau_body, then scale uniformly if any wheel
exceeds its limit (preserves torque direction).

Changes from legacy: uses W from ``SpacecraftParams`` instead of a hardcoded
NASA pyramid; outputs torque, not PWM (the torque -> PWM / speed step is
wheel_loop, blocked on OQ-3); fixes the W_inv sign bug below.

Related open questions: OQ-3 (wheel command interface).

Later:
    - 4-wheel null-space biasing (keep wheels away from zero speed).
"""
from __future__ import annotations

import math

import numpy as np
import numpy.typing as npt

from cloversat.datatypes.vector_types import Vec3


_ALLOCATION_CACHE: dict[tuple, npt.NDArray[np.float64]] = {}


def allocation_matrix(wheel_matrix: npt.NDArray[np.float64]) -> npt.NDArray[np.float64]:
    """Pseudoinverse of the (3 x n) wheel matrix, shape (n x 3).

    Raises:
        ValueError: If the matrix is not 3 x n with n >= 3, or is not finite.
    """
    wheel_matrix = np.asarray(wheel_matrix, dtype=np.float64)
    if wheel_matrix.ndim != 2 or wheel_matrix.shape[0] != 3 or wheel_matrix.shape[1] < 3:
        raise ValueError("wheel_matrix must be 3 x n with n >= 3 (spin axes as columns)")
    if not np.all(np.isfinite(wheel_matrix)):
        raise ValueError("wheel_matrix must be finite")
    # Minimum-norm solution: exact inverse for 3 wheels, smallest wheel torques for 4+.
    # The wheel geometry is fixed, so the SVD behind pinv is done once per matrix.
    key = (wheel_matrix.shape, wheel_matrix.tobytes())
    cached = _ALLOCATION_CACHE.get(key)
    if cached is None:
        if len(_ALLOCATION_CACHE) >= 8:
            _ALLOCATION_CACHE.clear()
        cached = _ALLOCATION_CACHE[key] = np.linalg.pinv(wheel_matrix)
        cached.setflags(write=False)
    return cached


def allocate_wheel_torque(
    tau_body: Vec3,
    wheel_matrix: npt.NDArray[np.float64],
    max_wheel_torque: float,
) -> npt.NDArray[np.float64]:
    """Split a body torque request across wheels.

    Args:
        tau_body: Requested torque [N*m], body frame.
        wheel_matrix: Spin axes as columns, (3, n).
        max_wheel_torque: Per-wheel torque limit [N*m].

    Returns:
        Per-wheel torque [N*m], shape (n,), scaled so no wheel exceeds its limit.

    Raises:
        ValueError: If ``tau_body`` is not a finite 3-vector or the limit is not positive.
    """
    tau_body = np.asarray(tau_body, dtype=np.float64)
    if tau_body.shape != (3,) or not all(math.isfinite(c) for c in tau_body.tolist()):
        raise ValueError("tau_body must be a finite 3-vector")
    if not math.isfinite(max_wheel_torque) or max_wheel_torque <= 0.0:
        raise ValueError("max_wheel_torque must be a positive number")

    tau_wheels = allocation_matrix(wheel_matrix) @ tau_body

    # Scale every wheel by the same factor (not per-wheel clipping) so the
    # delivered body torque keeps the requested direction.
    largest = np.max(np.abs(tau_wheels))
    if largest > max_wheel_torque:
        tau_wheels = tau_wheels * (max_wheel_torque / largest)
    return tau_wheels


# ---- LEGACY START: legacy/Controllers/PID_controller.py (reference only, not wired up) ----
import numpy as np
# [scaffold: disabled] from params import *


class PIDController:  # scaffold: class shell only; torque_to_pwm copied verbatim
    def torque_to_pwm(self, L):
        # Reaction wheel transformation matrix for the NASA configuration
        alpha = 1 / np.sqrt(3)
        beta = 1 / np.sqrt(3)
        gamma = 1 / np.sqrt(3)

        # If fourth reaction wheel is not mounted exactly how we want we can adjust alpha, beta, gamma
        # TODO: what is this for??
        # W =  [[1, 0, 0, alpha],
        #      [0, 1, 0, beta],
        #      [0, 0, 1, gamma]]

        # Transformation matrix that maps 3-axis torque to the 4 reaction wheels
        # TODO(bug): W_inv row 3 uses +alpha*gamma; the pseudoinverse needs -alpha*gamma.
        W_inv = np.array([[(1 + beta**2 + gamma**2), -alpha * beta, -alpha * gamma],
                          [-alpha * beta, (1 + alpha**2 + gamma**2), -beta * gamma],
                          [alpha * gamma, -beta * gamma, (1 + alpha**2 + beta**2)],
                          [alpha, beta, gamma]]) / (1 + alpha**2 + beta**2 + gamma**2)

        # Convert torque (L) to reaction wheel space (4 motors)
        motor_torques = np.matmul(W_inv, L)
        # temporary fix to remove some variability
        # motor_torques = np.append(L, np.array([0]))

        # Map the torque output to PWM range
        pwm = (motor_torques / MAX_RW_TORQUE) * MAX_PWM

        # Convert to integer values for actual PWM signals
        pwm = np.array([int(p) for p in pwm])

        # Ensure PWM is within bounds of motor constraints
        pwm = np.clip(pwm, -MAX_PWM * 1.0, MAX_PWM * 1.0)

        # pwm = np.array([0, 3000, 0, 0])

        return pwm
# ---- LEGACY END ----
