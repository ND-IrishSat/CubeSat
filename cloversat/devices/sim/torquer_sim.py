"""Simulated magnetorquers.

Purpose:  Implement the simulated device behind ``TorquerInterface`` and model
          the coils: voltage in, current through an R-L circuit, dipole out.
Inputs:   Flight side: ``set_torquer(axis, volts)``. Simulator side:
          ``step(dt)`` once per physics step.
Outputs:  Flight side: ``read_current(axis)``. Simulator side:
          ``dipole_body()``, which ``sim/dynamics.py`` crosses with the field.
Status:   [NEW]

Coil model: ``L di/dt = V - i R``, advanced with its exact solution over each
step, so it is stable for any step size. Dipole is
``dipole_per_amp * i`` along the coil axis. Voltage is clamped to the drive
limit and current to the current limit.
"""
from __future__ import annotations

from typing import Optional

import numpy as np
import numpy.typing as npt

from cloversat.config.spacecraft_params import TorquerSpec
from cloversat.datatypes.sample_types import Sample, SelfTestResult
from cloversat.datatypes.vector_types import Vec3
from cloversat.devices.interfaces.torquer_interface import TorquerInterface


class TorquerSim(TorquerInterface):
    """Simulated magnetorquer set (one coil per spec)."""

    def __init__(self, specs: list[TorquerSpec], inductance: float) -> None:
        if inductance <= 0.0:
            raise ValueError("inductance must be positive")
        self._axes = np.array([s.axis_body for s in specs], dtype=np.float64)
        self._dipole_per_amp = np.array([s.dipole_per_amp for s in specs], dtype=np.float64)
        self._resistance = np.array([s.resistance for s in specs], dtype=np.float64)
        self._max_voltage = np.array([s.max_voltage for s in specs], dtype=np.float64)
        self._max_current = np.array([s.max_current for s in specs], dtype=np.float64)
        self._inductance = inductance
        self._volts = np.zeros(len(specs))
        self._currents = np.zeros(len(specs))
        self._t = 0.0
        self._initialized = False

    # ---- flight side -------------------------------------------------
    def init(self) -> None:
        """Bring the coils up with zero drive. Safe to call more than once."""
        self._initialized = True

    def self_test(self) -> SelfTestResult:
        """Run the simulated device's self-test."""
        if not self._initialized:
            return SelfTestResult(False, code=1, detail="torquers are not initialized")
        return SelfTestResult(True)

    def set_torquer(self, axis: int, volts: float) -> None:
        """Drive coil ``axis`` at ``volts`` [V]; clamped to the drive limit."""
        if not self._initialized:
            raise RuntimeError("torquers must be initialized before use")
        limit = self._max_voltage[axis]
        self._volts[axis] = float(np.clip(volts, -limit, limit)) if np.isfinite(volts) else 0.0

    def read_current(self, axis: int) -> Optional[Sample[float]]:
        """Measured coil current [A]."""
        return Sample(value=float(self._currents[axis]), t=self._t, valid=True)

    def safe(self) -> None:
        """Zero every drive voltage. Coil current decays through the resistance."""
        self._volts[:] = 0.0

    # ---- simulator side ----------------------------------------------
    @property
    def volts(self) -> npt.NDArray[np.float64]:
        """Clamped drive voltages [V]."""
        return self._volts.copy()

    @property
    def currents(self) -> npt.NDArray[np.float64]:
        """True coil currents [A]."""
        return self._currents.copy()

    def max_dipole(self) -> npt.NDArray[np.float64]:
        """Largest steady dipole each coil can make [A*m^2]."""
        return self._dipole_per_amp * np.minimum(self._max_voltage / self._resistance, self._max_current)

    def step(self, t: float, dt: float) -> None:
        """Advance coil currents by ``dt`` [s] with the drive held constant."""
        steady = self._volts / self._resistance
        decay = np.exp(-dt * self._resistance / self._inductance)
        self._currents = np.clip(steady + (self._currents - steady) * decay, -self._max_current, self._max_current)
        self._t = t

    def dipole_body(self) -> Vec3:
        """True dipole now [A*m^2], body frame."""
        return self._axes.T @ (self._dipole_per_amp * self._currents)
