"""Banquet demo profile: placeholder spacecraft and control values for the sim demo.

Purpose:  Build a ``FlightConfig`` with demo values filled in so the simulated
          banquet demo can run the real pointing and control code.
Inputs:   Params dataclasses from this package.
Outputs:  ``build_demo_config()``.
Status:   [NEW]
Port from: none

Not flight values. Sources for each number are noted inline:
    - Rawan's "Reaction wheels" doc (Nov 2026): steel wheel, 60.29 g,
      47510.09 g*mm^2 about the axle.
    - "Reaction Wheel Calculations.xlsx": 5310 RPM max speed (assumed to hold
      for the steel wheel).
    - "New Reaction Wheel Module Design" slides: 3 kg 2U, 0.45 mN*m operating
      torque (Mk3 motor, assumed here), 0.0154 kg*m^2 long-axis inertia.

Related open questions: HW (wheel layout, patch placement, inertia), OQ-4 (gains).
"""
from __future__ import annotations

import numpy as np

from cloversat.config.control_params import ControlParams
from cloversat.config.flight_profile import FlightConfig
from cloversat.config.spacecraft_params import SpacecraftParams, WheelSpec

# ---- Reaction wheel (Rawan's steel wheel) ----
WHEEL_SPIN_INERTIA = 47510.09e-9  # [kg*m^2], from 47510.09 g*mm^2
WHEEL_MASS = 0.06029  # [kg]; WheelSpec has no mass field, kept here for reference
WHEEL_MAX_SPEED = 5310.0 * 2.0 * np.pi / 60.0  # [rad/s], 5310 RPM (spreadsheet, assumed)
WHEEL_MAX_TORQUE = 0.45e-3  # [N*m], slides' operating torque (assumed)

# ---- Spacecraft body (3 kg 2U, long axis +Z) ----
SAT_MASS = 3.0  # [kg]
SAT_DIMENSIONS = np.array([0.1, 0.1, 0.227])  # [m]


def _box_inertia(mass: float, dims: np.ndarray) -> np.ndarray:
    """Inertia tensor of a uniform solid box about its center [kg*m^2]."""
    x, y, z = dims
    return np.diag(
        [
            mass * (y * y + z * z) / 12.0,
            mass * (x * x + z * z) / 12.0,
            mass * (x * x + y * y) / 12.0,
        ]
    )


# ---- Starting PD gains (tuned later in the demo loop) ----
# Natural frequency ~0.25 rad/s, damping ~0.9, on the long-axis inertia.
# tau = -kp * q_err_vec - kd * omega, and q_err_vec ~ theta/2 for small angles,
# so the effective stiffness is kp/2 = I * wn^2 and kd = 2 * zeta * wn * I.
_WN = 0.25  # [rad/s]
_ZETA = 0.9
_I_LONG = 0.0154  # [kg*m^2]
KP = 2.0 * _I_LONG * _WN**2  # ~1.9e-3
KD = 2.0 * _ZETA * _WN * _I_LONG  # ~6.9e-3


def build_demo_config() -> FlightConfig:
    """Build the demo ``FlightConfig`` (sim backend, placeholder hardware values)."""
    wheels = [
        WheelSpec(
            spin_axis_inertia=WHEEL_SPIN_INERTIA,
            max_torque=WHEEL_MAX_TORQUE,
            max_speed=WHEEL_MAX_SPEED,
        )
        for _ in range(3)
    ]

    spacecraft = SpacecraftParams(
        inertia_body=_box_inertia(SAT_MASS, SAT_DIMENSIONS),
        dimensions=SAT_DIMENSIONS.copy(),
        # Placeholder mounting normals until mechanical confirms placement.
        panel_normal_body=np.array([1.0, 0.0, 0.0]),
        comm_patch_normal_body=np.array([0.0, 0.0, -1.0]),
        gps_patch_normal_body=np.array([0.0, 0.0, 1.0]),
        wheels=wheels,
        # Placeholder layout: three orthogonal wheels, one per body axis (columns).
        wheel_matrix=np.eye(3),
    )

    control = ControlParams(
        kp=KP,
        kd=KD,
        max_wheel_torque=WHEEL_MAX_TORQUE,
    )

    return FlightConfig(
        spacecraft=spacecraft,
        control=control,
        device_backend="sim",
    )
