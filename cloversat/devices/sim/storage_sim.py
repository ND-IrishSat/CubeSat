"""Simulated storage: the slots ``executive/persistence.py`` writes copies to.

Purpose:  Implement ``StorageInterface`` in memory, so BOOT can load and save
          ``PersistedState`` in a simulation without touching the disk.
Inputs:   ``write_copy(i, blob)``.
Outputs:  ``read_copy(i)``.
Status:   [NEW]
"""
from __future__ import annotations

from typing import Optional

from cloversat.datatypes.sample_types import SelfTestResult
from cloversat.devices.interfaces.storage_interface import StorageInterface


class StorageSim(StorageInterface):
    """Storage slots held in memory. Empty slots read back as None."""

    def __init__(self, n_slots: int = 3) -> None:
        self._slots: list[Optional[bytes]] = [None] * n_slots
        self._initialized = False

    def init(self) -> None:
        """Bring the device up. Safe to call more than once."""
        self._initialized = True

    def self_test(self) -> SelfTestResult:
        """Run the simulated device's self-test."""
        if not self._initialized:
            return SelfTestResult(False, code=1, detail="storage is not initialized")
        return SelfTestResult(True)

    def write_copy(self, i: int, blob: bytes) -> bool:
        """Store ``blob`` in slot ``i``; False if the slot does not exist."""
        if not 0 <= i < len(self._slots):
            return False
        self._slots[i] = bytes(blob)
        return True

    def read_copy(self, i: int) -> Optional[bytes]:
        """Read slot ``i``; None if it is empty or does not exist."""
        if not 0 <= i < len(self._slots):
            return None
        return self._slots[i]
