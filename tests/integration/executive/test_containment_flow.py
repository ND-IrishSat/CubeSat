"""Fault containment end to end: observations -> FDIR -> executor -> fake
drivers -> results -> FDIR, with the real state manager and SAFE.

The fake IMU breaks a channel until one of its actions is the fix. Real worker
threads run the actions, so each tick waits for the answer before moving on.
"""
import threading
import time
from dataclasses import replace
from types import SimpleNamespace

from cloversat.config.executive_params import ExecutiveParams, RecoveryRung
from cloversat.datatypes.command_types import Mode, ModeCommand, SubMode
from cloversat.datatypes.health_types import HealthReport
from cloversat.devices.interfaces.recovery_interface import RecoverableDevice
from cloversat.executive.actuator_safing import safe_actuators
from cloversat.executive.fault_containment import Reading
from cloversat.executive.fdir_checks import FdirChecks
from cloversat.executive.recovery_executor import RecoveryExecutor
from cloversat.executive.safe_mode import SafeMode
from cloversat.executive.state_manager import ModeHandler, StateManager

OTHER = [f"wheels.{n}" for n in ("roll", "pitch", "yaw", "skew")] + [f"torquers.{a}" for a in "xyz"] + ["sun_sensor.all"]


class Imu(RecoverableDevice):
    """Breaks ``broken`` channels until an action in ``fixes`` is run."""

    def __init__(self, broken=(), fixes=()):
        self.broken, self.fixes, self.calls = set(broken), set(fixes), []
        self.hang = {}

    def recovery_actions(self):
        return {name: (lambda n=name: self._run(n)) for name in ("resync", "init", "reset", "power_cycle")}

    def _run(self, name):
        self.calls.append(name)
        if name in self.hang:
            self.hang[name].wait(10)
        if name in self.fixes:
            self.broken.clear()
        return True


class Idle(ModeHandler):
    def __init__(self, mode, sim=None):
        self.mode, self.sim = mode, sim

    def enter(self, t):
        pass

    def step(self, estimate, flags, t):
        sub = self.sim.submode if (self.sim and self.mode is Mode.OPERATIONAL) else None
        return ModeCommand(mode=self.mode, submode=sub)

    def next_mode(self, estimate, flags, t):
        return None

    def exit(self, t):
        pass


class Sim:
    def __init__(self, imu, params=None, initial=Mode.OPERATIONAL, submode=SubMode.SUN_POINT):
        self.p = params or ExecutiveParams()
        self.imu, self.submode, self.t = imu, submode, 0.0
        self.fdir = FdirChecks(self.p)
        self.executor = RecoveryExecutor({"vn100": imu})
        handlers = {m: Idle(m, self) for m in Mode}
        handlers[Mode.SAFE] = SafeMode(self.p)
        self.sm = StateManager(self.p, handlers, initial)
        self.estimate = SimpleNamespace(attitude_valid=True, rates_valid=True)
        self.results = []
        self.down_until = -1.0
        self.modes = []
        self.flags = None
        self.eclipse = False
        self.dead = set()  # non-IMU channels returning invalid data

    def tick(self):
        t = self.t
        results = self.results + self.executor.poll(t)
        self.results = []
        obs = {}
        for q in OTHER:
            obs[q] = Reading(
                t, valid=q not in self.dead, value=(t,), unavailable=self.eclipse and q == "sun_sensor.all"
            )
        for c in ("gyro", "mag", "accel"):
            if t < self.down_until:
                continue                                    # device is down: no data
            obs[f"vn100.{c}"] = Reading(t, valid=c not in self.imu.broken, value=(t,))
        health = HealthReport(t=t, bus_voltage=self.p.fdir_limits.low_power_exit_v + 1)
        self.flags = self.fdir.evaluate(health, self.estimate, t, self.sm.mode, self.submode, obs, results)
        for a in self.flags.actions:
            if a.subsystem == "vn100":
                self.down_until = max(self.down_until, t + a.blackout_s)
            self.executor.submit(a, t)
            self._await(a)
        cmd = self.sm.step(self.estimate, self.flags, t)
        self.modes.append(self.sm.mode)
        self.submode = cmd.submode if cmd.submode else self.submode
        self.t += 1.0

    def _await(self, request):
        """Let the worker answer, unless the test made it hang on purpose."""
        if self.imu.hang.get(request.action):
            time.sleep(0.01)
            return
        end = time.time() + 2
        while time.time() < end:
            got = self.executor.poll(self.t)
            if got:
                self.results += got
                return
            time.sleep(0.001)

    def run(self, n):
        for _ in range(n):
            self.tick()

    def close(self):
        for e in self.imu.hang.values():
            e.set()
        self.executor.shutdown()


def fast(**kw):
    p = ExecutiveParams()
    for s in p.subsystems.values():
        s.retry_s = 100.0
    return replace(p, **kw)


def test_mag_loss_in_sun_point_is_recovered_in_place_without_leaving_operational():
    imu = Imu(broken={"mag"}, fixes={"init"})
    sim = Sim(imu, fast())
    sim.run(150)
    assert set(sim.modes) == {Mode.OPERATIONAL}
    assert imu.calls == ["resync", "init"]               # resync failed to fix it, init did
    assert sim.flags.device_states["vn100"] == "HEALTHY" and sim.flags.safe_reasons == set()
    sim.close()


def test_gyro_loss_in_sunlight_stays_operational_on_the_fallback_while_recovering():
    imu = Imu(broken={"gyro"}, fixes={"reset"})
    sim = Sim(imu, fast())
    sim.run(5)
    assert sim.sm.mode is Mode.OPERATIONAL and sim.flags.available_submodes["SUN_POINT"] == "sensor_mag"
    sim.run(200)
    assert imu.calls == ["resync", "init", "reset"]       # SUN_POINT affords each blackout
    assert set(sim.modes) == {Mode.OPERATIONAL}
    assert sim.flags.available_submodes["SUN_POINT"] == "sensor_gyro"
    sim.close()


def test_gyro_loss_in_eclipse_goes_to_safe_and_recovers_there():
    imu = Imu(broken={"gyro"}, fixes={"reset"})
    sim = Sim(imu, fast())
    sim.eclipse = True
    sim.run(5)
    assert sim.sm.mode is Mode.SAFE                       # no sun, so no fallback
    sim.run(400)
    assert sim.sm.mode is Mode.DETUMBLE and sim.flags.device_states["vn100"] == "HEALTHY"
    sim.close()


def test_recovery_the_mode_cannot_afford_waits_then_forces_a_safe_excursion():
    imu = Imu(broken={"mag"}, fixes={"init"})
    sim = Sim(imu, fast(max_degraded_s=60.0), submode=SubMode.GROUND_POINT)
    sim.run(55)
    assert set(sim.modes) == {Mode.OPERATIONAL}
    assert imu.calls == []                                # nothing it allows would help; init is blocked
    sim.run(40)
    assert Mode.SAFE in sim.modes                          # the deadline passed
    sim.run(300)
    assert "init" in imu.calls and sim.sm.mode is Mode.DETUMBLE


def test_unrecoverable_device_is_disabled_holds_safe_and_is_retried_slowly():
    imu = Imu(broken={"gyro", "mag", "accel"}, fixes=())
    sim = Sim(imu, fast())
    sim.run(200)
    assert sim.flags.device_states["vn100"] == "DISABLED" and sim.flags.disabled_subsystems == ["vn100"]
    assert sim.sm.mode is Mode.SAFE                       # DETUMBLE can't run without the IMU
    tried = len(imu.calls)
    sim.run(50)
    assert len(imu.calls) == tried                         # waiting, not hammering
    sim.run(200)                                           # past retry_s
    assert len(imu.calls) > tried and sim.sm.mode is Mode.SAFE
    sim.close()


def test_a_hung_driver_call_is_escaped_by_a_power_cycle():
    imu = Imu(broken={"mag"}, fixes={"power_cycle"})
    imu.hang = {"init": threading.Event()}
    p = fast()
    p.subsystems["vn100"].ladder = [
        RecoveryRung("init", blackout_s=3.0, timeout_s=10.0),
        RecoveryRung("reset", blackout_s=3.0, timeout_s=10.0),     # refused: the driver is wedged
        RecoveryRung("power_cycle", blackout_s=5.0, timeout_s=10.0),
    ]
    sim = Sim(imu, p)
    sim.run(200)
    assert imu.calls == ["init", "power_cycle"]
    assert sim.flags.device_states["vn100"] == "HEALTHY" and set(sim.modes) == {Mode.OPERATIONAL}
    sim.close()


def test_failed_startup_safing_holds_safe_until_a_retry_succeeds():
    class Wheels(RecoverableDevice):
        def __init__(self):
            self.broken, self.safed = True, 0

        def init(self):
            pass

        def safe(self):
            if self.broken:
                raise OSError("bus stuck")
            self.safed += 1

        def recovery_actions(self):
            return {"safe": self.safe}

    wheels = Wheels()
    p = fast()
    sim = Sim(Imu(), p, initial=Mode.DETUMBLE)
    sim.executor = RecoveryExecutor({"vn100": sim.imu, "wheels": wheels})
    sim.results = safe_actuators({"wheels": wheels}, p)
    sim.run(100)
    assert sim.sm.mode is Mode.SAFE and "isolation_unconfirmed" in sim.flags.faults
    wheels.broken = False
    sim.run(200)
    assert wheels.safed == 1 and sim.sm.mode is Mode.DETUMBLE
    sim.close()


class Wheels(RecoverableDevice):
    """Accepts a per-axis or whole-board safe; its init changes nothing."""

    def recovery_actions(self):
        actions = {f"safe:{n}": lambda: True for n in ("roll", "pitch", "yaw", "skew")}
        return {**actions, "safe": lambda: True, "init": lambda: True}


def impossible_operational(rates, rates_valid=True, observations_bad=("wheels.roll", "wheels.pitch")):
    """SAFE with two wheels gone, for ten minutes."""
    p = fast()
    p.subsystems["wheels"].retry_s = 1e9
    sim = Sim(Imu(), p, initial=Mode.SAFE)
    sim.executor = RecoveryExecutor({"vn100": sim.imu, "wheels": Wheels()})
    sim.dead = set(observations_bad)
    sim.estimate = SimpleNamespace(attitude_valid=True, rates_valid=rates_valid, omega_body=(rates, 0.0, 0.0))
    sim.run(600)
    sim.close()
    return sim


def test_safe_is_held_while_operational_is_impossible_and_rates_are_low():
    sim = impossible_operational(rates=0.001)
    assert set(sim.modes) == {Mode.SAFE}
    assert "safe_held: operational impossible" in sim.flags.faults


def test_safe_still_exits_to_detumble_when_rates_are_high_or_unknown():
    for kwargs in (dict(rates=0.5), dict(rates=0.001, rates_valid=False)):
        assert Mode.DETUMBLE in impossible_operational(**kwargs).modes, kwargs


def test_safe_exits_normally_when_operational_is_possible():
    sim = impossible_operational(rates=0.001, observations_bad=("wheels.roll",))
    assert Mode.DETUMBLE in sim.modes
