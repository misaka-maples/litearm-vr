"""ROS-compatible timestamps without a dependency on ROS."""

from __future__ import annotations

from dataclasses import dataclass

from .errors import ValidationError


@dataclass(frozen=True, slots=True, order=True)
class SampleTimestamp:
    """Collection time in the clock selected for this device session."""

    sec: int
    nanosec: int

    def __post_init__(self) -> None:
        if type(self.sec) is not int or not -(2**31) <= self.sec < 2**31:
            raise ValidationError("timestamp sec must fit ROS int32 seconds")
        if type(self.nanosec) is not int or not 0 <= self.nanosec < 1_000_000_000:
            raise ValidationError("timestamp nanosec must be in 0..999999999")

    @classmethod
    def from_nanoseconds(cls, value: int) -> SampleTimestamp:
        """Normalize an integer timestamp, including negative times."""
        if type(value) is not int:
            raise ValidationError("timestamp nanoseconds must be int")
        return cls(*divmod(value, 1_000_000_000))


__all__ = ["SampleTimestamp"]
