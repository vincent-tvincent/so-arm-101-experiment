"""One-worker, latest-only wrapper for synchronous LeRobot IK calls."""

from __future__ import annotations

import threading
import time
from concurrent.futures import Future, ThreadPoolExecutor
from dataclasses import dataclass
from typing import Callable, Generic, TypeVar


T = TypeVar("T")


@dataclass(frozen=True, slots=True)
class IKJobResult(Generic[T]):
    generation: int
    completed_monotonic_ns: int
    value: T | None
    error: Exception | None
    stale: bool
    missed_deadline: bool


class LatestOnlyIKWorker(Generic[T]):
    """Run at most one non-cancelable IK call and discard late generations.

    Python cannot safely cancel an already-running native/solver call.  A new
    submission therefore invalidates the older generation.  Its result may
    finish, but :meth:`poll` reports it as stale and it can never authorize a
    dispatch.
    """

    def __init__(
        self,
        *,
        clock_ns: Callable[[], int] = time.monotonic_ns,
    ) -> None:
        self.clock_ns = clock_ns
        self._executor = ThreadPoolExecutor(max_workers=1, thread_name_prefix="so101-ik")
        self._lock = threading.Lock()
        self._generation = 0
        self._future: Future[T] | None = None
        self._future_generation: int | None = None
        self._deadline_ns: int | None = None
        self._closed = False

    @property
    def generation(self) -> int:
        with self._lock:
            return self._generation

    def submit(self, solve: Callable[[], T], *, deadline_ns: int) -> int:
        if not callable(solve):
            raise TypeError("solve must be callable")
        now = self.clock_ns()
        if isinstance(deadline_ns, bool) or deadline_ns <= now:
            raise ValueError("deadline_ns must be in the future")
        with self._lock:
            if self._closed:
                raise RuntimeError("IK worker is closed")
            self._generation += 1
            generation = self._generation
            previous = self._future
            if previous is not None and not previous.running():
                previous.cancel()
            self._future = self._executor.submit(solve)
            self._future_generation = generation
            self._deadline_ns = int(deadline_ns)
            return generation

    def invalidate(self) -> int:
        with self._lock:
            self._generation += 1
            if self._future is not None and not self._future.running():
                self._future.cancel()
            return self._generation

    def poll(self) -> IKJobResult[T] | None:
        with self._lock:
            future = self._future
            generation = self._future_generation
            deadline = self._deadline_ns
            current_generation = self._generation
            if future is None or generation is None or deadline is None:
                return None
            if not future.done():
                return None
            self._future = None
            self._future_generation = None
            self._deadline_ns = None
        completed = self.clock_ns()
        stale = generation != current_generation
        try:
            value = future.result()
            error: Exception | None = None
        except Exception as exc:  # solver failures are returned to the controller
            value = None
            error = exc
        return IKJobResult(
            generation=generation,
            completed_monotonic_ns=completed,
            value=value,
            error=error,
            stale=stale,
            missed_deadline=completed > deadline,
        )

    def close(self) -> None:
        with self._lock:
            if self._closed:
                return
            self._closed = True
            self._generation += 1
            if self._future is not None and not self._future.running():
                self._future.cancel()
        self._executor.shutdown(wait=True, cancel_futures=True)

    def __enter__(self) -> "LatestOnlyIKWorker[T]":
        return self

    def __exit__(self, exc_type, exc_value, traceback) -> None:
        self.close()
