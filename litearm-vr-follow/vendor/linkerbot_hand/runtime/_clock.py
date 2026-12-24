"""Injectable clock boundary shared by runtime schedulers."""

from __future__ import annotations

import sys
import threading
import time
from contextlib import contextmanager
from typing import Protocol, cast

from ..api.errors import ValidationError


class RuntimeClock(Protocol):
    """Wall, monotonic, and interruptible wait operations used by the runtime."""

    def monotonic(self) -> float: ...

    def time(self) -> float: ...

    def wait(self, event: threading.Event, timeout: float | None) -> bool: ...


class SystemClock:
    """Production clock implemented by the Python standard library."""

    @staticmethod
    def monotonic() -> float:
        return time.monotonic()

    @staticmethod
    def time() -> float:
        return time.time()

    @staticmethod
    def time_ns() -> int:
        return time.time_ns()

    @staticmethod
    def wait(event: threading.Event, timeout: float | None) -> bool:
        return event.wait(timeout)


@contextmanager
def low_latency_waits(clock: RuntimeClock):
    """Avoid Linux timer coalescing on this actor thread only.

    Event wakeups remain interruptible, with no spinning or real-time priority.
    Other platforms, custom schedulers and unavailable prctl keep ordinary waits.
    Restore the inherited setting when the actor exits.
    """
    prctl = None
    previous = 0
    if (
        sys.platform == "linux"
        and isinstance(clock, SystemClock)
        and clock.wait is SystemClock.wait
        and clock.monotonic is SystemClock.monotonic
    ):
        import ctypes

        try:
            prctl = ctypes.CDLL(None, use_errno=True).prctl
            prctl.argtypes = [ctypes.c_int, *([ctypes.c_ulong] * 4)]
            prctl.restype = ctypes.c_int
            previous = prctl(30, 0, 0, 0, 0)  # PR_GET_TIMERSLACK, nanoseconds
            if previous <= 0 or prctl(29, 1, 0, 0, 0) != 0:
                prctl = None
        except (AttributeError, OSError):
            prctl = None
    try:
        yield
    finally:
        if prctl is not None:
            prctl(29, previous, 0, 0, 0)


def collection_time(clock: RuntimeClock) -> tuple[float, int]:
    """Read collection time once; old injected clocks retain their precision."""
    nanoseconds = getattr(clock, "time_ns", None)
    # A legacy SystemClock subclass may override only time(). Its inherited
    # time_ns must not silently bypass that injected clock. Explicit nanosecond
    # implementations (including ROS CollectionClock) retain integer precision.
    if nanoseconds is SystemClock.time_ns and clock.time is not SystemClock.time:
        nanoseconds = None
    if callable(nanoseconds):
        value = nanoseconds()
        if type(value) is not int:
            raise ValidationError("clock.time_ns() must return int")
        return value / 1_000_000_000, value
    value = clock.time()
    return value, round(value * 1_000_000_000)


def resolve_clock(clock: object | None) -> RuntimeClock:
    """Validate an injected clock without reading it during construction."""

    if clock is None:
        return SystemClock()
    for name in ("monotonic", "time", "wait"):
        if not callable(getattr(clock, name, None)):
            raise ValidationError(f"clock must provide callable {name}()")
    return cast(RuntimeClock, clock)


__all__ = ["RuntimeClock", "SystemClock", "resolve_clock"]
