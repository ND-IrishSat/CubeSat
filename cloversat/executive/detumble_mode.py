"""DETUMBLE mode.

Purpose:  Torquers only (B-cross law). Exit when sensed rates stay below the
          threshold for N seconds.
Inputs:   ``StateEstimate`` (``omega_body``, ``rates_valid``), ``ExecutiveParams``
          (``detumble_rate_threshold`` [rad/s], ``detumble_hold_s`` [s]).
Outputs:  ``ModeCommand`` (no target); next mode ORIENT_TRANSITION.
Status:   [NEW] thresholds are placeholders until OQ-4 is settled.
Port from: legacy/Simulator/simulator.py ``check_state`` (reference only)

Exit uses ``StateEstimate.omega_body`` only, never true rates (the legacy bug).
Invalid rates reset the hold timer: the mode only exits on a continuous run of
valid, low readings.

Related open questions: OQ-4 (detumble threshold/time).
"""
from __future__ import annotations

from typing import TYPE_CHECKING, Optional

import numpy as np

from cloversat.datatypes.command_types import Mode, ModeCommand
from cloversat.executive.state_manager import ModeHandler

if TYPE_CHECKING:
    from cloversat.config.executive_params import ExecutiveParams
    from cloversat.datatypes.state_types import StateEstimate
    from cloversat.executive.fdir_checks import FdirFlags


class DetumbleMode(ModeHandler):
    """DETUMBLE: B-cross until rates are below threshold for the hold time."""

    mode = Mode.DETUMBLE

    def __init__(self, params: ExecutiveParams) -> None:
        if params.detumble_rate_threshold is None or params.detumble_hold_s is None:
            raise ValueError("ExecutiveParams.detumble_rate_threshold and detumble_hold_s are required")
        if params.detumble_rate_threshold <= 0 or params.detumble_hold_s < 0:
            raise ValueError("detumble_rate_threshold must be positive and detumble_hold_s nonnegative")
        self._threshold = float(params.detumble_rate_threshold)
        self._hold_s = float(params.detumble_hold_s)
        self._low_since: Optional[float] = None
        self.reason = "detumbling"

    @property
    def stable(self) -> bool:
        """True once the rates have stayed low for the hold time (exit criteria met)."""
        return self.reason == "rates low"

    def enter(self, t: float) -> None:
        self._low_since = None
        self.reason = "detumbling"

    def step(self, estimate: StateEstimate, flags: FdirFlags, t: float) -> ModeCommand:
        return ModeCommand(mode=Mode.DETUMBLE)

    def next_mode(self, estimate: StateEstimate, flags: FdirFlags, t: float) -> Optional[Mode]:
        low = estimate.rates_valid and float(np.linalg.norm(estimate.omega_body)) < self._threshold
        if not low:
            self._low_since = None
            return None
        if self._low_since is None:
            self._low_since = t
        if t - self._low_since >= self._hold_s:
            self.reason = "rates low"
            return Mode.ORIENT_TRANSITION
        return None

    def exit(self, t: float) -> None:
        self._low_since = None
