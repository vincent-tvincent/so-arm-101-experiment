"""Motion-owner and epoch invalidation primitive shared by all backends."""

from __future__ import annotations

import threading
from dataclasses import dataclass


class MotionLeaseError(RuntimeError):
    """Raised when a caller attempts to dispatch without the active lease."""


@dataclass(frozen=True, slots=True)
class MotionLeaseSnapshot:
    epoch: int
    owner: str | None


class MotionLease:
    """Serialize motion ownership and invalidate queued work on stop/fault."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._epoch = 0
        self._owner: str | None = None

    def snapshot(self) -> MotionLeaseSnapshot:
        with self._lock:
            return MotionLeaseSnapshot(self._epoch, self._owner)

    def acquire(self, owner: str) -> MotionLeaseSnapshot:
        if not isinstance(owner, str) or not owner:
            raise ValueError("owner must be a non-empty string")
        with self._lock:
            if self._owner is not None and self._owner != owner:
                raise MotionLeaseError(
                    f"motion is already owned by {self._owner!r}"
                )
            self._owner = owner
            return MotionLeaseSnapshot(self._epoch, self._owner)

    def require(self, *, owner: str, epoch: int) -> None:
        with self._lock:
            if self._owner != owner or self._epoch != epoch:
                raise MotionLeaseError(
                    "motion lease is stale or belongs to another controller: "
                    f"requested owner={owner!r}, epoch={epoch}; "
                    f"active owner={self._owner!r}, epoch={self._epoch}"
                )

    def release(self, owner: str) -> MotionLeaseSnapshot:
        with self._lock:
            if self._owner != owner:
                raise MotionLeaseError(
                    f"cannot release motion owned by {self._owner!r} as {owner!r}"
                )
            self._owner = None
            return MotionLeaseSnapshot(self._epoch, None)

    def invalidate_and_release(self) -> MotionLeaseSnapshot:
        """Advance the epoch so every queued old-epoch dispatch becomes stale."""

        with self._lock:
            self._epoch += 1
            self._owner = None
            return MotionLeaseSnapshot(self._epoch, None)
