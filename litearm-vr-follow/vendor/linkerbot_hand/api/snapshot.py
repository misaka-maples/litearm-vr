"""Latest available business values, without a repeated per-joint expansion."""

from __future__ import annotations

from dataclasses import dataclass, fields
from typing import get_type_hints

from ._readings import _is_finite_number
from ._sample_view import SampleView
from .device_info import DeviceInfo
from .errors import ValidationError
from .faults import describe_fault
from .readings import (
    AngleSample,
    ConfiguredAccelerationSample,
    ConfiguredAngleSample,
    ConfiguredSpeedSample,
    ConfiguredTorqueSample,
    CurrentLimitSample,
    CurrentSample,
    FaultSample,
    ForceSample,
    MeasuredSpeedSample,
    MotionTimeSample,
    PositionKdSample,
    PositionKpSample,
    RawNumber,
    TemperatureLimitSample,
    TemperatureSample,
    TorqueKdSample,
    TorqueLimitSample,
    TorqueSample,
    VoltageLimitSample,
    VoltageSample,
)
from .stall import (
    LimitCompensationSample,
    StallDetectionTimeSample,
    StallHoldCurrentSample,
    StallHoldTorqueSample,
    StallThresholdSample,
)


@dataclass(frozen=True, slots=True)
class JointState(SampleView):
    """Explicit per-joint convenience view; not sensor_msgs/JointState."""

    index: int
    name: str
    angle_raw: RawNumber | None = None
    angle_percent: float | None = None
    rad: float | None = None
    measured_speed_raw: RawNumber | None = None
    configured_speed_raw: RawNumber | None = None
    current_raw: RawNumber | None = None
    current_limit_raw: RawNumber | None = None
    torque_limit_raw: RawNumber | None = None
    torque_raw: RawNumber | None = None
    temperature_raw: RawNumber | None = None
    fault_statuses: tuple[str, ...] | None = None

    def __post_init__(self) -> None:
        if type(self.index) is not int or self.index < 0:
            raise ValidationError("joint index must be a non-negative int")
        if not isinstance(self.name, str) or not self.name:
            raise ValidationError("joint name must be a non-empty str")
        for field in fields(self):
            if field.name in {"index", "name", "fault_statuses"}:
                continue
            value = getattr(self, field.name)
            if value is not None and not _is_finite_number(value):
                raise ValidationError(f"{field.name} must be finite numeric or None")
        if self.fault_statuses is not None:
            if not isinstance(self.fault_statuses, tuple):
                raise ValidationError("fault_statuses must be a tuple or None")
            for code in self.fault_statuses:
                describe_fault(code)


class _SnapshotViews(SampleView):
    __slots__ = ("_device_info_view",)
    _device_info_view: DeviceInfo | None


@dataclass(frozen=True, slots=True)
class HandSnapshot(_SnapshotViews):
    """Latest complete value per channel; unavailable channels are None."""

    angles: AngleSample | None = None
    measured_speeds: MeasuredSpeedSample | None = None
    configured_speeds: ConfiguredSpeedSample | None = None
    configured_accelerations: ConfiguredAccelerationSample | None = None
    currents: CurrentSample | None = None
    current_limits: CurrentLimitSample | None = None
    position_kp: PositionKpSample | None = None
    position_kd: PositionKdSample | None = None
    torque_kd: TorqueKdSample | None = None
    torques_limits: TorqueLimitSample | None = None
    torques: TorqueSample | None = None
    temperatures: TemperatureSample | None = None
    force: ForceSample | None = None
    fault_statuses: FaultSample | None = None
    voltages: VoltageSample | None = None
    motion_times: MotionTimeSample | None = None
    stall_detection_times: StallDetectionTimeSample | None = None
    stall_thresholds: StallThresholdSample | None = None
    stall_hold_currents: StallHoldCurrentSample | None = None
    limit_compensations: LimitCompensationSample | None = None
    voltage_limits: VoltageLimitSample | None = None
    temperature_limits: TemperatureLimitSample | None = None
    stall_hold_torques: StallHoldTorqueSample | None = None
    configured_angles: ConfiguredAngleSample | None = None
    configured_torques: ConfiguredTorqueSample | None = None

    def __post_init__(self) -> None:
        for name, expected in _CHANNEL_TYPES.items():
            value = getattr(self, name)
            if value is not None and not isinstance(value, expected):
                raise ValidationError(f"{name} has an invalid sample type")

    @property
    def snapshot_sequence(self) -> int:
        """Cache revision for wait_for_snapshot, excluded from sample payloads."""
        return self._native("snapshot_sequence", 0)

    @property
    def connection_generation(self) -> int:
        return self._native("connection_generation", 0)

    @property
    def captured_at(self) -> float:
        return self._native("captured_at", 0.0)

    @property
    def device_info(self) -> DeviceInfo | None:
        from ._projections import project_device_info

        if hasattr(self, "_device_info_view"):
            return self._device_info_view
        source = self._native("device_info")
        view = (
            project_device_info(source)
            if source is not None and source.meta.valid
            else None
        )
        object.__setattr__(self, "_device_info_view", view)
        return view

    @property
    def joints(self) -> tuple[JointState, ...]:
        from ._projections import project_joints

        return project_joints(self)


__all__ = ["HandSnapshot", "JointState"]

_CHANNEL_TYPES = {
    name: annotation.__args__[0]
    for name, annotation in get_type_hints(HandSnapshot).items()
    if name in HandSnapshot.__dataclass_fields__
}
