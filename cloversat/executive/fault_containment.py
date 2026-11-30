"""Per-subsystem fault containment.

Purpose:  Notice that a device or one of its channels has gone bad, take it out
          of use, try to bring it back with a ladder of recovery actions, and
          say whether the current mode can still run. Keeps the rest of the
          spacecraft running instead of falling back to SAFE for every fault.
Inputs:   ``Reading`` per channel, ``ActionResult`` per finished action, the
          current mode and sub-mode, ``ExecutiveParams`` (subsystems, blackout
          allowances, capability requirements).
Outputs:  ``ContainmentOutput``: ``ActionRequest``s for an executor to perform,
          channel and device states, and the conditions FDIR turns into SAFE
          reasons.
Status:   [NEW]
Port from: none

FDIR never touches a device. It asks for an action by name and reads the result
back next tick, so everything here is testable with fake readings.

We don't try to find the root cause. A channel is judged only on what is
observable (invalid, stale, non-finite, frozen), the whole device is recovered
by a ladder of actions ordered cheapest first, and each rung is verified before
the next is tried. Which rung worked is the diagnosis.

Two explicit machines, both drawn in ``docs/state_flow.md``:

``ChannelState`` (one per sensor or axis; decides only whether it is *used*):
    HEALTHY -> DETECT      first bad tick
    DETECT  -> ISOLATED    ``detect_ticks`` bad ticks in a row
    DETECT  -> HEALTHY     a good tick; one bad sample costs nothing
    ISOLATED -> HEALTHY    ``verify_good_samples`` good readings in a row

``DeviceState`` (one per physical device; owns recovery):
    HEALTHY -> DETECT -> ISOLATED   follows its channels
    ISOLATED -> RECOVERING          the next rung's blackout fits the mode
    RECOVERING -> HEALTHY           every channel verified
    RECOVERING -> ISOLATED          the rung failed or timed out; try the next
    ISOLATED -> DISABLED            the ladder is used up, or the device keeps
                                    failing (``flap_limit``)
    DISABLED -> ISOLATED            ``retry_s`` later: slow retry, not a reboot

Recovering a device blacks out all its channels, including healthy ones. A rung
runs only if every channel it disturbs tolerates its ``blackout_s`` in the
current mode (``blackout_allowance_s``); cheap rungs (0 s) always run. While a
blackout is in progress those channels are not judged. A mode that can't spare
the blackout waits, and ``max_degraded_s`` bounds the wait: past it FDIR raises
a SAFE reason, where every blackout is allowed.

Requirements are listed per mode and per sub-mode as named alternatives.
Only the home sub-mode, SUN_POINT, decides whether OPERATIONAL is possible; the
others are reported as available or not in ``available_submodes``.
Actuators have one channel per axis: only a lost axis is told ``safe``, but a
recovery rung acts on the whole device.

SAFE is still the answer when the mode loses its capability (no alternative in
``capability_requirements`` is intact), when too long a needed channel has been
isolated, when several devices fail together (a shared power or bus cause), or
when an actuator can't be confirmed safed (after isolation or at startup).
An unconfirmed actuator is told ``safe`` again every ``safe_retry_s``.

Blanking (e.g. the mag while torquers fire) and saturation (a gyro clipping
during a tumble) are not faults: ``Reading.blanked`` / ``saturated`` readings
are neither good nor bad evidence.

Not built: the controller holding steady during a blackout, and attribution
from estimator residuals (plausible but wrong data).
"""
from __future__ import annotations

import copy
import math
from dataclasses import dataclass, field
from enum import Enum
from typing import TYPE_CHECKING, Callable, Collection, Iterable, Mapping, Optional, Sequence

from cloversat.datatypes.command_types import Mode, SubMode
from cloversat.executive.param_checks import (
    CONDITIONS,
    containment_problems,
    is_positive_number,
    parse_requirement,
)

if TYPE_CHECKING:
    from cloversat.config.executive_params import ExecutiveParams, SubsystemFdirParams

OBSERVE = "observe"
SAFE_ACTION = "safe"
# BOOT and SAFE both leave through DETUMBLE, so they are judged by what
# DETUMBLE needs: SAFE must not exit into a mode that can't run.
EXIT_MODE = Mode.DETUMBLE
# The sub-mode everything returns to. OPERATIONAL is possible while it is.
HOME_SUBMODE = SubMode.SUN_POINT


class ChannelState(Enum):
    HEALTHY = "healthy"
    DETECT = "detect"
    ISOLATED = "isolated"


CHANNEL_STATE_TRANSITIONS: dict[ChannelState, frozenset[ChannelState]] = {
    ChannelState.HEALTHY: frozenset({ChannelState.DETECT}),
    ChannelState.DETECT: frozenset({ChannelState.HEALTHY, ChannelState.ISOLATED}),
    ChannelState.ISOLATED: frozenset({ChannelState.HEALTHY}),
}


class DeviceState(Enum):
    HEALTHY = "healthy"
    DETECT = "detect"
    ISOLATED = "isolated"
    RECOVERING = "recovering"
    DISABLED = "disabled"


DEVICE_STATE_TRANSITIONS: dict[DeviceState, frozenset[DeviceState]] = {
    DeviceState.HEALTHY: frozenset({DeviceState.DETECT}),
    DeviceState.DETECT: frozenset({DeviceState.HEALTHY, DeviceState.ISOLATED}),
    DeviceState.ISOLATED: frozenset({DeviceState.HEALTHY, DeviceState.RECOVERING, DeviceState.DISABLED}),
    DeviceState.RECOVERING: frozenset({DeviceState.HEALTHY, DeviceState.ISOLATED}),
    DeviceState.DISABLED: frozenset({DeviceState.HEALTHY, DeviceState.ISOLATED}),
}


def is_safe_action(action: str) -> bool:
    """``safe`` (the whole device) or ``safe:<channel>`` (one axis of it)."""
    return action == SAFE_ACTION or action.startswith(f"{SAFE_ACTION}:")


@dataclass(frozen=True)
class Reading:
    """One channel's data for this tick, as the caller summarizes it.

    Attributes:
        t: Time of the reading [s].
        valid: The driver's own validity flag (``Sample.valid``).
        value: The numbers, if frozen or non-finite detection should see them.
        saturated: The sensor is clipping. Not a fault, and not usable data.
        blanked: Briefly disturbed on purpose (e.g. the mag while torquers
            fire). The channel still counts toward the mode's capability.
        unavailable: Can't provide data in current conditions (the sun sensor
            in eclipse). Not a fault, but the channel can't be relied on, so it
            does not count toward capability.
    """

    t: float
    valid: bool = True
    value: Optional[tuple[float, ...]] = None
    saturated: bool = False
    blanked: bool = False
    unavailable: bool = False


@dataclass(frozen=True)
class ActionRequest:
    """Ask the executor to run a named driver action.

    Attributes:
        id: Unique per request, echoed in the ``ActionResult``.
        subsystem: Device name.
        action: ``safe``, ``safe:<channel>``, ``resync``, ``init``, ``reset``,
            ``power_cycle``...
        timeout_s: Fail it if it hasn't finished by then [s].
        blackout_s: Channels are unavailable this long [s].
    """

    id: int
    subsystem: str
    action: str
    timeout_s: float
    blackout_s: float = 0.0


@dataclass(frozen=True)
class ActionResult:
    request_id: int
    subsystem: str
    action: str
    ok: bool
    detail: str = ""


@dataclass
class ContainmentOutput:
    """What one ``update`` decided.

    The four booleans become SAFE reasons in FDIR.
    """

    actions: list[ActionRequest]
    channel_states: dict[str, ChannelState]
    device_states: dict[str, DeviceState]
    disabled: list[str]
    faults: list[str]
    capability_lost: bool = False
    # Usable sub-mode name -> the alternative it would run on ("" if none listed).
    available_submodes: dict[str, str] = field(default_factory=dict)
    operational_lost: bool = False
    sun_seek_capable: bool = True
    degraded_too_long: bool = False
    common_cause: bool = False
    isolation_unconfirmed: bool = False


def mode_key(mode: Mode, submode: Optional[SubMode]) -> str:
    """``OPERATIONAL:SUN_POINT``, or just the mode name outside OPERATIONAL."""
    return f"{mode.name}:{submode.name}" if submode is not None else mode.name


def recent_count(times: Iterable[float], t: float, window_s: float) -> int:
    """How many of ``times`` fall in the window ending at ``t``. A pure function
    of the history, like ``is_boot_loop``, so it clears itself as time passes."""
    return sum(1 for x in times if 0 <= t - x <= window_s)


class ChannelMonitor:
    """Decides, from readings alone, whether a channel is used."""

    def __init__(self, name: str, params: SubsystemFdirParams) -> None:
        self.name = name
        self._p = params
        self.state = ChannelState.HEALTHY
        self.isolated_since: Optional[float] = None
        self.available = True  # False while conditions rule it out (eclipse)
        self._bad = 0
        self._good = 0
        self._last_seen: Optional[float] = None
        self._last_value: Optional[tuple[float, ...]] = None
        self._same = 0

    def update(self, reading: Optional[Reading], t: float, blackout: bool = False) -> None:
        """``blackout`` is True while the device is being recovered on purpose."""
        if reading is not None:
            self.available = not reading.unavailable
        verdict = self._judge(reading, t, blackout)
        if verdict is None:
            return
        if verdict:
            self._good, self._bad = 0, self._bad + 1
            if self.state is ChannelState.HEALTHY:
                self._goto(ChannelState.DETECT)
            if self.state is ChannelState.DETECT and self._bad >= self._p.detect_ticks:
                self._goto(ChannelState.ISOLATED)
                self.isolated_since = t
        else:
            self._bad, self._good = 0, self._good + 1
            if self.state is ChannelState.DETECT:
                self._goto(ChannelState.HEALTHY)
            elif self.state is ChannelState.ISOLATED and self._good >= self._p.verify_good_samples:
                self._goto(ChannelState.HEALTHY)
                self.isolated_since = None

    def _judge(self, reading: Optional[Reading], t: float, blackout: bool) -> Optional[bool]:
        """True = bad evidence, False = good, None = no evidence either way."""
        if blackout or (reading is not None and (reading.blanked or reading.unavailable)):
            self._last_seen = t if reading is None else reading.t
            self._same = 0
            return None
        if reading is None:
            if self._last_seen is None:
                self._last_seen = t
            return True if t - self._last_seen > self._p.stale_after_s else None
        if reading.saturated:
            return None
        if not reading.valid or t - reading.t > self._p.stale_after_s:
            return True
        if reading.value is not None:
            if not all(math.isfinite(x) for x in reading.value):
                return True
            fresh = self._last_seen is None or reading.t > self._last_seen
            if fresh:
                self._same = self._same + 1 if reading.value == self._last_value else 1
                self._last_value = reading.value
                if self._same >= self._p.frozen_samples:
                    self._last_seen = reading.t
                    return True
        self._last_seen = reading.t
        return False

    def _goto(self, nxt: ChannelState) -> None:
        if nxt not in CHANNEL_STATE_TRANSITIONS[self.state]:
            raise RuntimeError(f"channel {self.name}: {self.state.name} -> {nxt.name} is not allowed")
        self.state = nxt


class DeviceMonitor:
    """Owns one device's recovery: the ladder, verification, retry and give-up."""

    def __init__(
        self,
        name: str,
        params: SubsystemFdirParams,
        channels: Mapping[str, ChannelMonitor],
        next_id: Callable[[], int],
    ) -> None:
        self.name = name
        self._p = params
        self._channels = channels
        self._next_id = next_id
        self.state = DeviceState.HEALTHY
        self.isolated_since: Optional[float] = None
        self._rung = 0
        self._pending: Optional[tuple[int, float, float]] = None  # id, started, timeout
        self._blackout_until = -math.inf
        self._settle_until = -math.inf
        self._isolations: list[float] = []
        self._disabled_at = 0.0
        self._told_safe: set[str] = set()  # actuator channels already told

    @property
    def qualified_channels(self) -> list[str]:
        return [f"{self.name}.{c}" for c in self._channels]

    def in_blackout(self, t: float) -> bool:
        """True while a recovery rung is deliberately taking the device away."""
        return self._pending is not None or t < self._blackout_until

    def update(
        self,
        t: float,
        results: Sequence[ActionResult],
        allows: Callable[[Sequence[str], float], bool],
    ) -> list[ActionRequest]:
        """Advance one tick. ``allows(channels, blackout_s)`` is the mode gate."""
        actions: list[ActionRequest] = []
        for r in results:
            if r.subsystem == self.name:
                self._apply_result(r, t)
        states = [c.state for c in self._channels.values()]
        any_isolated = ChannelState.ISOLATED in states
        any_detect = ChannelState.DETECT in states
        all_healthy = all(s is ChannelState.HEALTHY for s in states)
        # No rung can be verified while every isolated channel is unavailable.
        unverifiable = any_isolated and not any(
            c.available for c in self._channels.values() if c.state is ChannelState.ISOLATED
        )

        if self._p.actuator:
            self._safe_lost_axes(actions)

        if self.state is DeviceState.HEALTHY and (any_isolated or any_detect):
            self._goto(DeviceState.DETECT)
        if self.state is DeviceState.DETECT:
            if any_isolated:
                self._begin_isolation(t)
            elif all_healthy:
                self._goto(DeviceState.HEALTHY)
            return actions

        if self.state is DeviceState.ISOLATED:
            if all_healthy:
                self._recovered()
            elif recent_count(self._isolations, t, self._p.flap_window_s) >= self._p.flap_limit:
                self._disable(t)
            elif not unverifiable:
                self._try_next_rung(t, allows, actions)
        elif self.state is DeviceState.RECOVERING:
            if all_healthy:
                self._recovered()
            elif self._pending is not None:
                if t - self._pending[1] > self._pending[2]:
                    self._pending = None  # hung: give up on this rung
                    self._blackout_until = -math.inf
                    self._goto(DeviceState.ISOLATED)
            elif t >= self._settle_until:
                if unverifiable:
                    self._settle_until = t + self._p.settle_s  # wait to be able to judge
                else:
                    self._goto(DeviceState.ISOLATED)  # verified nothing: next rung
        elif self.state is DeviceState.DISABLED:
            if all_healthy:
                self._recovered()
            elif t - self._disabled_at >= self._p.retry_s:
                self._rung = 0
                self._goto(DeviceState.ISOLATED)
        return actions

    def _begin_isolation(self, t: float) -> None:
        self._goto(DeviceState.ISOLATED)
        self.isolated_since = t
        self._isolations.append(t)
        self._isolations = [x for x in self._isolations if t - x <= self._p.flap_window_s]
        self._rung = 0

    def _safe_lost_axes(self, actions: list[ActionRequest]) -> None:
        """Tell each newly isolated actuator channel to go safe, once. Only that
        axis, so the healthy ones keep working. The result says if it worked."""
        for name, c in self._channels.items():
            if c.state is ChannelState.HEALTHY:
                self._told_safe.discard(name)
            elif c.state is ChannelState.ISOLATED and name not in self._told_safe:
                self._told_safe.add(name)
                action = SAFE_ACTION if len(self._channels) == 1 else f"{SAFE_ACTION}:{name}"
                actions.append(ActionRequest(self._next_id(), self.name, action, timeout_s=2.0))

    def _try_next_rung(
        self, t: float, allows: Callable[[Sequence[str], float], bool], actions: list[ActionRequest]
    ) -> None:
        ladder = self._p.ladder
        if self._rung >= len(ladder):
            self._disable(t)
            return
        rung = ladder[self._rung]
        if not allows(self.qualified_channels, rung.blackout_s):
            return  # the mode can't spare it yet; max_degraded_s bounds the wait
        self._rung += 1
        self._goto(DeviceState.RECOVERING)
        self._blackout_until = t + rung.blackout_s
        if rung.name == OBSERVE:
            self._pending = None
            self._settle_until = t + rung.timeout_s
            return
        request = ActionRequest(self._next_id(), self.name, rung.name, rung.timeout_s, rung.blackout_s)
        self._pending = (request.id, t, rung.timeout_s)
        actions.append(request)

    def _apply_result(self, r: ActionResult, t: float) -> None:
        if is_safe_action(r.action):
            return  # tracked for all actuators by FaultContainment
        if self._pending is None or r.request_id != self._pending[0]:
            return  # a late answer to a rung already given up on
        self._pending = None
        if r.ok:
            self._settle_until = max(t, self._blackout_until) + self._p.settle_s
        else:
            self._blackout_until = -math.inf
            self._goto(DeviceState.ISOLATED)

    def _recovered(self) -> None:
        self._goto(DeviceState.HEALTHY)
        self.isolated_since = None
        self._rung = 0
        self._pending = None

    def _disable(self, t: float) -> None:
        self._goto(DeviceState.DISABLED)
        self._disabled_at = t
        self._pending = None

    def _goto(self, nxt: DeviceState) -> None:
        if nxt is self.state:
            return
        if nxt not in DEVICE_STATE_TRANSITIONS[self.state]:
            raise RuntimeError(f"device {self.name}: {self.state.name} -> {nxt.name} is not allowed")
        self.state = nxt


class FaultContainment:
    """All devices, plus the mode-level judgments built on them."""

    def __init__(self, params: ExecutiveParams) -> None:
        # A private copy: if the live params are corrupted later, FDIR's
        # checksum notices, and containment keeps working from what was valid.
        p = copy.deepcopy(
            {
                "subsystems": params.subsystems,
                "allowance": params.blackout_allowance_s,
                "requirements": params.capability_requirements,
                "max_degraded_s": params.max_degraded_s,
                "common_cause_count": params.common_cause_count,
                "common_cause_window_s": params.common_cause_window_s,
                "safe_retry_s": params.safe_retry_s,
            }
        )
        self._allowance: dict[str, dict[str, float]] = p["allowance"]
        self._requirements: dict[str, dict[str, list[str]]] = p["requirements"]
        self._conditions: Collection[str] = ()
        self._max_degraded_s: float = p["max_degraded_s"]
        self._cc_count: int = p["common_cause_count"]
        self._cc_window: float = p["common_cause_window_s"]
        self._safe_retry_s: float = p["safe_retry_s"]
        # (device, safe action) whose last attempt failed -> when last asked.
        # Not tied to a device's state: startup safing reports here too, and
        # only a successful ``safe`` clears an entry.
        self._unsafed: dict[tuple[str, str], float] = {}
        self._ids = 0
        self.channels: dict[str, ChannelMonitor] = {}
        self.devices: dict[str, DeviceMonitor] = {}
        for name, sub in p["subsystems"].items():
            chans = {c: ChannelMonitor(f"{name}.{c}", sub) for c in sub.channels}
            self.channels.update({f"{name}.{c}": m for c, m in chans.items()})
            self.devices[name] = DeviceMonitor(name, sub, chans, self._next_id)
        # Channels some mode depends on. Others never force a SAFE excursion.
        self._needed: set[str] = set()
        for alts in self._requirements.values():
            for item in (i for alt in alts.values() for i in alt):
                name, count = parse_requirement(item)
                if count is not None:
                    self._needed |= set(self._channels_of(name))
                elif name not in CONDITIONS:
                    self._needed.add(name)

    def _channels_of(self, subsystem: str) -> list[str]:
        return [q for q in self.channels if q.startswith(f"{subsystem}.")]

    @classmethod
    def from_params(cls, params: ExecutiveParams) -> Optional[FaultContainment]:
        """None if the containment params are unusable."""
        scalars = (
            params.max_degraded_s,
            params.common_cause_count,
            params.common_cause_window_s,
            params.safe_retry_s,
        )
        if containment_problems(params) or not all(is_positive_number(x) for x in scalars):
            return None
        return cls(params)

    def _next_id(self) -> int:
        self._ids += 1
        return self._ids

    def update(
        self,
        readings: Mapping[str, Reading],
        results: Sequence[ActionResult],
        mode: Mode,
        submode: Optional[SubMode],
        t: float,
        conditions: Collection[str] = (),
    ) -> ContainmentOutput:
        """Advance every channel and device one tick.

        ``readings`` is keyed by qualified channel (``vn100.gyro``); a missing
        key means no data arrived for that channel. ``conditions`` names the
        estimate flags that are true now (``orbit_valid``).
        """
        self._conditions = conditions
        for device in self.devices.values():
            blackout = device.in_blackout(t)
            for q in device.qualified_channels:
                self.channels[q].update(readings.get(q), t, blackout)

        key = mode_key(mode, submode)

        def allows(channels: Sequence[str], blackout_s: float) -> bool:
            return self._allows(key, mode.name, channels, blackout_s)

        actions: list[ActionRequest] = []
        for device in self.devices.values():
            actions += device.update(t, results, allows)
        actions += self._retry_safe(results, t)

        return ContainmentOutput(
            actions=actions,
            channel_states={q: c.state for q, c in self.channels.items()},
            device_states={n: d.state for n, d in self.devices.items()},
            disabled=sorted(n for n, d in self.devices.items() if d.state is DeviceState.DISABLED),
            faults=self._faults(),
            capability_lost=self._capability_lost(mode),
            available_submodes=self._available_submodes(),
            operational_lost=self._lost(mode_key(Mode.OPERATIONAL, HOME_SUBMODE)),
            sun_seek_capable=not self._lost("SAFE_SUN_SEEK"),
            degraded_too_long=self._degraded_too_long(t),
            common_cause=self._common_cause(),
            isolation_unconfirmed=bool(self._unsafed),
        )

    def _retry_safe(self, results: Sequence[ActionResult], t: float) -> list[ActionRequest]:
        for r in results:
            if not is_safe_action(r.action):
                continue
            if not r.ok:
                self._unsafed[(r.subsystem, r.action)] = t
            elif r.action == SAFE_ACTION:
                # The whole device is safe, so every axis of it is.
                self._unsafed = {k: v for k, v in self._unsafed.items() if k[0] != r.subsystem}
            else:
                self._unsafed.pop((r.subsystem, r.action), None)
        due = [key for key, asked in self._unsafed.items() if t - asked >= self._safe_retry_s]
        for key in due:
            self._unsafed[key] = t
        return [ActionRequest(self._next_id(), device, action, timeout_s=2.0) for device, action in due]

    def _allows(self, key: str, mode_name: str, channels: Sequence[str], blackout_s: float) -> bool:
        if blackout_s <= 0:
            return True
        table = self._allowance.get(key, self._allowance.get(mode_name, {}))
        return all(table.get(q, table.get("*", 0.0)) >= blackout_s for q in channels)

    def _usable(self, qualified: str) -> bool:
        c = self.channels.get(qualified)
        return c is not None and c.state is not ChannelState.ISOLATED and c.available

    def _met(self, item: str) -> bool:
        name, count = parse_requirement(item)
        if count is not None:
            return sum(self._usable(q) for q in self._channels_of(name)) >= count
        if name in CONDITIONS:
            return name in self._conditions
        return self._usable(name)

    def _intact(self, key: str) -> list[str]:
        """Names of the intact alternatives under ``key``, most preferred first."""
        alternatives = self._requirements.get(key, {})
        return [name for name, items in alternatives.items() if all(self._met(i) for i in items)]

    def _lost(self, key: str) -> bool:
        return key in self._requirements and not self._intact(key)

    def _capability_lost(self, mode: Mode) -> bool:
        if mode in (Mode.SAFE, Mode.BOOT):
            mode = EXIT_MODE
        submode = HOME_SUBMODE if mode is Mode.OPERATIONAL else None
        return self._lost(mode_key(mode, submode))

    def _available_submodes(self) -> dict[str, str]:
        available = {}
        for submode in SubMode:
            key = mode_key(Mode.OPERATIONAL, submode)
            if not self._lost(key):
                available[submode.name] = next(iter(self._intact(key)), "")
        return available

    def _degraded_too_long(self, t: float) -> bool:
        for q in self._needed:
            c = self.channels.get(q)
            if c is None:
                continue
            device = self.devices[q.split(".", 1)[0]]
            if (
                c.state is ChannelState.ISOLATED
                and c.available
                and device.state is not DeviceState.DISABLED
                and c.isolated_since is not None
                and t - c.isolated_since > self._max_degraded_s
            ):
                return True
        return False

    def _common_cause(self) -> bool:
        down = [
            d.isolated_since
            for d in self.devices.values()
            if d.state in (DeviceState.ISOLATED, DeviceState.RECOVERING) and d.isolated_since is not None
        ]
        return len(down) >= self._cc_count and max(down) - min(down) <= self._cc_window

    def _faults(self) -> list[str]:
        faults = [f"channel:{q}:{c.state.value}" for q, c in self.channels.items() if c.state is not ChannelState.HEALTHY]
        faults += [f"device:{n}:{d.state.value}" for n, d in self.devices.items() if d.state is not DeviceState.HEALTHY]
        return faults
