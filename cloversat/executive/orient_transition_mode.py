"""ORIENT_TRANSITION mode.

Purpose:  Deploy if not yet deployed, acquire initial attitude, get a GPS fix,
          and slew to the sun. Exit to OPERATIONAL once attitude and orbit are
          valid and the sun error has stayed inside tolerance.
Inputs:   ``StateEstimate`` (validity flags, rates), ``ExecutiveParams``
          (``pointing_error_tolerance`` [rad], ``detumble_hold_s`` [s] as the
          settle time, ``rate_tolerance`` [rad/s] as the loss-of-control
          limit), a ``sun_error`` callable, optional ``DeploymentSequence``.
Outputs:  ``ModeCommand`` (the sun target is attached by whoever builds
          targets: ``control/``); next mode OPERATIONAL, or DETUMBLE if the
          rate climbs past ``rate_tolerance``.
Status:   [NEW] deployment and attitude acquisition are still open (OQ-5).
          ``DeploymentSequence`` is a stub, so the deploy step is not run yet;
          the parameter is kept so it can be wired in without a new signature.
Port from: none

``sun_error(estimate)`` returns the angle between the current attitude and the
sun target [rad], or None if it can't be computed. It is passed in because the
target geometry lives in ``control/`` and ``estimation/``, not here.

Related open questions: OQ-5 (initial attitude acquisition), HW (deployment
mechanism, GPS receiver).
"""
from __future__ import annotations

from typing import TYPE_CHECKING, Callable, Optional

import numpy as np

from cloversat.datatypes.command_types import Mode, ModeCommand
from cloversat.executive.state_manager import ModeHandler

if TYPE_CHECKING:
    from cloversat.config.executive_params import ExecutiveParams
    from cloversat.datatypes.state_types import StateEstimate
    from cloversat.executive.deployment_sequence import DeploymentSequence
    from cloversat.executive.fdir_checks import FdirFlags


class OrientTransitionMode(ModeHandler):
    """ORIENT_TRANSITION: deploy, acquire attitude, get a GPS fix, find the sun."""

    mode = Mode.ORIENT_TRANSITION

    def __init__(
        self,
        params: ExecutiveParams,
        deployment: Optional[DeploymentSequence] = None,
        sun_error: Optional[Callable[[StateEstimate], Optional[float]]] = None,
    ) -> None:
        required = (params.pointing_error_tolerance, params.detumble_hold_s, params.rate_tolerance)
        if any(value is None for value in required):
            raise ValueError("ExecutiveParams.pointing_error_tolerance, detumble_hold_s and rate_tolerance are required")
        self._tolerance = float(params.pointing_error_tolerance)
        self._hold_s = float(params.detumble_hold_s)
        self._abort_rate = float(params.rate_tolerance)
        self._deployment = deployment
        self._sun_error = sun_error
        self._good_since: Optional[float] = None
        self.reason = "orienting to the sun"

    def enter(self, t: float) -> None:
        self._good_since = None
        self.reason = "orienting to the sun"

    def step(self, estimate: StateEstimate, flags: FdirFlags, t: float) -> ModeCommand:
        return ModeCommand(mode=Mode.ORIENT_TRANSITION)

    def next_mode(self, estimate: StateEstimate, flags: FdirFlags, t: float) -> Optional[Mode]:
        if estimate.rates_valid and float(np.linalg.norm(estimate.omega_body)) > self._abort_rate:
            self.reason = "lost control"
            return Mode.DETUMBLE
        error = self._sun_error(estimate) if self._sun_error is not None else 0.0
        ready = (
            estimate.attitude_valid
            and estimate.orbit_valid
            and error is not None
            and error < self._tolerance
        )
        if not ready:
            self._good_since = None
            return None
        if self._good_since is None:
            self._good_since = t
        if t - self._good_since >= self._hold_s:
            self.reason = "sun acquired"
            return Mode.OPERATIONAL
        return None

    def exit(self, t: float) -> None:
        self._good_since = None
