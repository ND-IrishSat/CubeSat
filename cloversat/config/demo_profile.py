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
from cloversat.config.spacecraft_params import SpacecraftParams, TorquerSpec, WheelSpec

# ---- Reaction wheel (Rawan's steel wheel) ----
WHEEL_SPIN_INERTIA = 47510.09e-9  # [kg*m^2], from 47510.09 g*mm^2
WHEEL_MASS = 0.06029  # [kg]; WheelSpec has no mass field, kept here for reference
WHEEL_MAX_SPEED = 5310.0 * 2.0 * np.pi / 60.0  # [rad/s], 5310 RPM (spreadsheet, assumed)
WHEEL_MAX_TORQUE = 0.45e-3  # [N*m], slides' operating torque (assumed)

# ---- Spacecraft body (3 kg 2U, long axis +Z) ----
SAT_MASS = 3.0  # [kg]
SAT_DIMENSIONS = np.array([0.1, 0.1, 0.227])  # [m]


# ---- Antennas (PLACEHOLDERS until the comms team supplies the patch patterns) ----
COMM_HALF_BEAMWIDTH = np.radians(10.0)  # narrow: the station must be within 10 deg of the comm boresight
GPS_HALF_FOV = np.radians(45.0)  # wider: the GPS patch tracks with zenith within 45 deg

# ---- Magnetorquers (legacy air-core coil, legacy/params.py) ----
TORQUER_TURNS = 341
TORQUER_AREA = 0.007901  # [m^2]
TORQUER_RESISTANCE = 41.9  # [ohm]
TORQUER_INDUCTANCE = 8.0  # [H]; not a TorquerSpec field, passed to the coil model
TORQUER_MAX_VOLTAGE = 5.0  # [V]
TORQUER_MAX_CURRENT = 0.4  # [A]

# ---- Detumble and momentum dump (placeholders sized for the demo) ----
BCROSS_GAIN = 2.0e-4  # B-cross k: saturates the coils above about 0.3 deg/s
DUMP_GAIN = 1.0e-2  # [1/s]
# The coils shed only about 1e-6 N*m*s per second, so the band is narrow.
DUMP_H_START = 2.5e-3  # [N*m*s], about 500 RPM on one wheel
DUMP_H_STOP = 2.0e-3  # [N*m*s]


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
        # Mounting normals (placeholders until mechanical confirms placement).
        # The deployed panels face opposite the comm patch, so the +Z small
        # face points at the sun in sun point; the GPS patch is assumed on +Z
        # too. Sun sensors are planned on both Z faces and two side faces;
        # +X is the side sensor the targets roll toward the sun.
        panel_normal_body=np.array([0.0, 0.0, 1.0]),
        comm_patch_normal_body=np.array([0.0, 0.0, -1.0]),
        gps_patch_normal_body=np.array([0.0, 0.0, 1.0]),
        sun_sensor_normal_body=np.array([1.0, 0.0, 0.0]),
        wheels=wheels,
        comm_half_beamwidth=COMM_HALF_BEAMWIDTH,
        gps_half_fov=GPS_HALF_FOV,
        torquers=[
            TorquerSpec(
                axis_body=axis,
                dipole_per_amp=TORQUER_TURNS * TORQUER_AREA,
                resistance=TORQUER_RESISTANCE,
                max_voltage=TORQUER_MAX_VOLTAGE,
                max_current=TORQUER_MAX_CURRENT,
            )
            for axis in np.eye(3)
        ],
        # Placeholder layout: three orthogonal wheels, one per body axis (columns).
        wheel_matrix=np.eye(3),
    )

    control = ControlParams(
        kp=KP,
        kd=KD,
        max_wheel_torque=WHEEL_MAX_TORQUE,
        bcross_gain=BCROSS_GAIN,
        dump_gain=DUMP_GAIN,
        dump_h_start=DUMP_H_START,
        dump_h_stop=DUMP_H_STOP,
    )

    return FlightConfig(
        spacecraft=spacecraft,
        control=control,
        device_backend="sim",
    )
