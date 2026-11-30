"""Recovery actions a device offers.

Purpose:  Let FDIR's recovery ladder act on a device without knowing its
          driver. A driver lists named actions; the executor calls them.
Inputs:   n/a
Outputs:  ``RecoverableDevice.recovery_actions() -> {name: callable}``.
Status:   [NEW]
Port from: none

Action names match ``RecoveryRung.name`` in ``ExecutiveParams.subsystems``:
    safe         put an actuator in its safe state (existing ``safe()``).
    safe:<ch>    the same for one axis, e.g. ``safe:w2`` or ``safe:x``. A device
                 with several actuator channels must offer one per channel.
    resync       cheap: flush buffers, re-read config.
    init         reconnect and re-apply config (the driver's ``init()``).
    reset        the device's own reset command (e.g. the VN-100's ``reset()``).
    power_cycle  switch the device's rail off and on. Provided by whatever owns
                 the switch, not by the sensor driver.

A name a device doesn't offer is skipped by the executor with a failed result,
so the ladder moves on. An action returns False to say it failed; returning
None counts as success, so ``init()`` can be offered as is. An action that
raises is a failure.

Actions must be safe to call from a worker thread, and must not assume the
device is in any particular state: they run precisely when it is misbehaving.
"""
from __future__ import annotations

from typing import Callable, Optional

RecoveryAction = Callable[[], Optional[bool]]


class RecoverableDevice:
    """Mix-in for drivers that can be recovered. The default offers nothing."""

    def recovery_actions(self) -> dict[str, RecoveryAction]:
        return {}
