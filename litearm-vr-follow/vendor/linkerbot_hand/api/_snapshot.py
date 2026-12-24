"""Atomic cache state; per-joint views are derived only on explicit access."""

from dataclasses import dataclass

from ._device_info import DeviceInfo
from ._readings import FaultSample, ForceSample, _RawVectorSample


@dataclass(frozen=True, slots=True)
class HandSnapshot:
    captured_at: float
    snapshot_sequence: int
    connection_generation: int
    device_info: DeviceInfo | None = None
    angles: _RawVectorSample | None = None
    measured_speeds: _RawVectorSample | None = None
    configured_speeds: _RawVectorSample | None = None
    configured_accelerations: _RawVectorSample | None = None
    currents: _RawVectorSample | None = None
    current_limits: _RawVectorSample | None = None
    position_kp: _RawVectorSample | None = None
    position_kd: _RawVectorSample | None = None
    torque_kd: _RawVectorSample | None = None
    torques_limits: _RawVectorSample | None = None
    torques: _RawVectorSample | None = None
    temperatures: _RawVectorSample | None = None
    force: ForceSample | None = None
    faults: FaultSample | None = None
    voltages: _RawVectorSample | None = None
    motion_times: _RawVectorSample | None = None
    stall_detection_times: _RawVectorSample | None = None
    stall_thresholds: _RawVectorSample | None = None
    stall_hold_currents: _RawVectorSample | None = None
    limit_compensations: _RawVectorSample | None = None
    voltage_limits: _RawVectorSample | None = None
    temperature_limits: _RawVectorSample | None = None
    configured_angles: _RawVectorSample | None = None
    configured_torques: _RawVectorSample | None = None
    stall_hold_torques: _RawVectorSample | None = None
