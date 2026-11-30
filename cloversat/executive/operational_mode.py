"""OPERATIONAL mode.

Purpose:  SUN_POINT by default. GROUND_POINT, MOMENTUM_DUMP, and GPS_POINT
          preempt it when needed and always return to it.
Inputs:   ``StateEstimate``, station visibility, wheel momentum, GPS fix age,
          ``ExecutiveParams`` / dump thresholds.
Outputs:  ``ModeCommand`` with ``submode`` set (target built in control/).
Status:   [NEW] the priority rules below are a proposal for OQ-6; every
          threshold is a placeholder.
Port from: none

Rules (``select_submode``), checked in priority order from SUN_POINT:
    GROUND_POINT   while the station is visible.
    MOMENTUM_DUMP  when wheel momentum passes ``dump_h_start``; ends below
                   ``dump_h_stop`` (hysteresis).
    GPS_POINT      when the last GPS fix is older than ``gps_refix_period_s``
                   (off when None); ends when the receiver produces a new fix
                   (fix age under ``gps_fresh_s``). The receiver only tracks
                   with its patch facing the sky, so the fix itself is the
                   evidence the pointing worked.
A sub-mode that ends goes back to SUN_POINT; GPS point and dumping also yield
to a pass that starts. Moves only along ``SUBMODE_TRANSITIONS``.

Not handled yet: holding attitude in eclipse, and leaving ground point early
once the downlink is done (see docs/future_improvements.md).

``station_visible(estimate, t)`` and ``gps_fix_age(t)`` are passed in
because station geometry lives in ``estimation/`` and the fix age comes from
the GPS driver / estimator.

Related open questions: OQ-6 (priority scheduler vs fixed cycle), OQ-7.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import TYPE_CHECKING, Callable, Optional

import numpy as np

from cloversat.datatypes.command_types import Mode, ModeCommand, SubMode
from cloversat.executive.state_manager import SUBMODE_TRANSITIONS, ModeHandler

if TYPE_CHECKING:
    from cloversat.config.executive_params import ExecutiveParams
    from cloversat.datatypes.state_types import StateEstimate
    from cloversat.executive.fdir_checks import FdirFlags


@dataclass(frozen=True)
class SubmodeInputs:
    """What ``select_submode`` looks at this tick.

    Attributes:
        station_visible: The ground station is above its mask.
        h_wheels: Wheel momentum magnitude [N*m*s].
        fix_age_s: Seconds since the last valid GPS fix.
    """

    station_visible: bool
    h_wheels: float
    fix_age_s: float


@dataclass(frozen=True)
class SubmodeRules:
    """Thresholds for ``select_submode``. All placeholders (OQ-6).

    Attributes:
        dump_h_start: Start a dump above this momentum [N*m*s].
        dump_h_stop: End a dump below this momentum [N*m*s].
        gps_refix_period_s: Fix age that calls for GPS point [s]; None = never.
        gps_fresh_s: A fix younger than this ends GPS point [s].
    """

    dump_h_start: float
    dump_h_stop: float
    gps_refix_period_s: Optional[float] = None
    gps_fresh_s: float = 2.0


def select_submode(current: SubMode, inputs: SubmodeInputs, rules: SubmodeRules) -> tuple[SubMode, str]:
    """This tick's sub-mode and a short reason when it changes (OQ-6 proposal)."""
    if current is SubMode.SUN_POINT:
        if inputs.station_visible:
            return SubMode.GROUND_POINT, "station in view"
        if inputs.h_wheels > rules.dump_h_start:
            return SubMode.MOMENTUM_DUMP, "wheel momentum high"
        if rules.gps_refix_period_s is not None and inputs.fix_age_s > rules.gps_refix_period_s:
            return SubMode.GPS_POINT, "GPS fix is old"
        return current, ""
    if current is SubMode.GROUND_POINT:
        return (SubMode.SUN_POINT, "station out of view") if not inputs.station_visible else (current, "")
    if current is SubMode.MOMENTUM_DUMP:
        if inputs.station_visible:
            return SubMode.SUN_POINT, "pausing dump for the pass"
        if inputs.h_wheels < rules.dump_h_stop:
            return SubMode.SUN_POINT, "momentum dumped"
        return current, ""
    if current is SubMode.GPS_POINT:
        if inputs.station_visible:
            return SubMode.SUN_POINT, "pausing GPS for the pass"
        if inputs.fix_age_s < rules.gps_fresh_s:
            return SubMode.SUN_POINT, "GPS fix taken"
        return current, ""
    return SubMode.SUN_POINT, "unknown sub-mode"


class OperationalMode(ModeHandler):
    """OPERATIONAL: sub-mode selection and pointing."""

    mode = Mode.OPERATIONAL

    def __init__(
        self,
        params: ExecutiveParams,
        rules: SubmodeRules,
        station_visible: Callable[[StateEstimate, float], bool],
        gps_fix_age: Callable[[float], float],
    ) -> None:
        if not 0.0 <= rules.dump_h_stop < rules.dump_h_start:
            raise ValueError("need 0 <= dump_h_stop < dump_h_start")
        self._rules = rules
        self._station_visible = station_visible
        self._gps_fix_age = gps_fix_age
        self.submode = SubMode.SUN_POINT
        self.reason = "operational"

    def enter(self, t: float) -> None:
        self.submode = SubMode.SUN_POINT
        self.reason = "sun point (home)"

    def step(self, estimate: StateEstimate, flags: FdirFlags, t: float) -> ModeCommand:
        inputs = SubmodeInputs(
            station_visible=bool(self._station_visible(estimate, t)),
            h_wheels=float(np.linalg.norm(estimate.h_wheels_body)) if estimate.wheels_valid else 0.0,
            fix_age_s=float(self._gps_fix_age(t)),
        )
        nxt, reason = select_submode(self.submode, inputs, self._rules)
        if nxt is not self.submode:
            if nxt not in SUBMODE_TRANSITIONS[self.submode]:
                raise RuntimeError(f"{self.submode.name} -> {nxt.name} is not an allowed sub-mode change")
            self.submode, self.reason = nxt, reason
        return ModeCommand(mode=Mode.OPERATIONAL, submode=self.submode)

    def next_mode(self, estimate: StateEstimate, flags: FdirFlags, t: float) -> Optional[Mode]:
        return None  # OPERATIONAL leaves only for SAFE, which FDIR forces

    def exit(self, t: float) -> None:
        pass
