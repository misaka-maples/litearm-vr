"""Build canonical samples after the protocol boundary validates numeric data."""

from __future__ import annotations

import math

from ..api._readings import (
    FaultSample,
    SampleMeta,
    _RawVectorSample,
)
from ..api._snapshot import HandSnapshot
from ..api.errors import ProtocolError
from ..capabilities.force import FORCE_QUERIES
from ..capabilities.types import DeviceCapabilities, TelemetrySemantic
from ..protocols.base import SamplePayload, sample_within_range
from ._force_samples import ForceSampleBuilder

SAMPLE_ATTRIBUTES = {
    TelemetrySemantic.CONFIGURED_ANGLES: "configured_angles",
    TelemetrySemantic.CONFIGURED_TORQUES: "configured_torques",
    TelemetrySemantic.STALL_HOLD_TORQUES: "stall_hold_torques",
    TelemetrySemantic.ANGLES: "angles",
    TelemetrySemantic.MEASURED_SPEEDS: "measured_speeds",
    TelemetrySemantic.CONFIGURED_SPEEDS: "configured_speeds",
    TelemetrySemantic.CONFIGURED_ACCELERATIONS: "configured_accelerations",
    TelemetrySemantic.CURRENTS: "currents",
    TelemetrySemantic.CURRENT_LIMITS: "current_limits",
    TelemetrySemantic.VOLTAGE_LIMITS: "voltage_limits",
    TelemetrySemantic.TEMPERATURE_LIMITS: "temperature_limits",
    TelemetrySemantic.POSITION_KP: "position_kp",
    TelemetrySemantic.POSITION_KD: "position_kd",
    TelemetrySemantic.TORQUE_KD: "torque_kd",
    TelemetrySemantic.TORQUES_LIMITS: "torques_limits",
    TelemetrySemantic.TORQUES: "torques",
    TelemetrySemantic.TEMPERATURES: "temperatures",
    TelemetrySemantic.FORCE: "force",
    TelemetrySemantic.FORCE_FNS: "force",
    TelemetrySemantic.FORCE_FT: "force",
    TelemetrySemantic.FORCE_FTS: "force",
    TelemetrySemantic.FORCE_FD: "force",
    TelemetrySemantic.FORCE_FDS: "force",
    TelemetrySemantic.FORCE_PX: "force",
    TelemetrySemantic.FAULTS: "faults",
    TelemetrySemantic.VOLTAGES: "voltages",
    TelemetrySemantic.MOTION_TIMES: "motion_times",
    TelemetrySemantic.STALL_DETECTION_TIMES: "stall_detection_times",
    TelemetrySemantic.STALL_THRESHOLDS: "stall_thresholds",
    TelemetrySemantic.STALL_HOLD_CURRENTS: "stall_hold_currents",
    TelemetrySemantic.LIMIT_COMPENSATIONS: "limit_compensations",
}

_VECTOR_NAMES = {
    TelemetrySemantic.CONFIGURED_ANGLES: "ConfiguredAngleSample",
    TelemetrySemantic.CONFIGURED_TORQUES: "ConfiguredTorqueSample",
    TelemetrySemantic.STALL_HOLD_TORQUES: "StallHoldTorqueSample",
    TelemetrySemantic.MEASURED_SPEEDS: "MeasuredSpeedSample",
    TelemetrySemantic.CONFIGURED_SPEEDS: "ConfiguredSpeedSample",
    TelemetrySemantic.CONFIGURED_ACCELERATIONS: "ConfiguredAccelerationSample",
    TelemetrySemantic.CURRENTS: "CurrentSample",
    TelemetrySemantic.CURRENT_LIMITS: "CurrentLimitSample",
    TelemetrySemantic.VOLTAGE_LIMITS: "VoltageLimitSample",
    TelemetrySemantic.TEMPERATURE_LIMITS: "TemperatureLimitSample",
    TelemetrySemantic.POSITION_KP: "PositionKpSample",
    TelemetrySemantic.POSITION_KD: "PositionKdSample",
    TelemetrySemantic.TORQUE_KD: "TorqueKdSample",
    TelemetrySemantic.TORQUES_LIMITS: "TorqueLimitSample",
    TelemetrySemantic.TORQUES: "TorqueSample",
    TelemetrySemantic.TEMPERATURES: "TemperatureSample",
    TelemetrySemantic.FAULTS: "FaultSample",
    TelemetrySemantic.VOLTAGES: "VoltageSample",
    TelemetrySemantic.MOTION_TIMES: "MotionTimeSample",
    TelemetrySemantic.STALL_DETECTION_TIMES: "StallDetectionTimeSample",
    TelemetrySemantic.STALL_THRESHOLDS: "StallThresholdSample",
    TelemetrySemantic.STALL_HOLD_CURRENTS: "StallHoldCurrentSample",
    TelemetrySemantic.LIMIT_COMPENSATIONS: "LimitCompensationSample",
}


def build_sample(
    payload: SamplePayload,
    meta: SampleMeta,
    capabilities: DeviceCapabilities,
    *,
    force_builder: ForceSampleBuilder | None = None,
):
    if payload.semantic in FORCE_QUERIES:
        return (force_builder or ForceSampleBuilder()).build(
            payload, meta, capabilities
        )
    if payload.semantic is TelemetrySemantic.FAULTS:
        return FaultSample(raw=payload.raw, meta=meta, statuses=payload.fault_statuses)
    name = (
        "AngleSample"
        if payload.semantic is TelemetrySemantic.ANGLES
        else _VECTOR_NAMES[payload.semantic]
    )
    return _RawVectorSample(raw=payload.raw, meta=meta, sample_name=name)


def validate_payload_shape(
    payload: SamplePayload, capabilities: DeviceCapabilities
) -> None:
    """Check decoded payload shape against the selected profile."""

    telemetry = capabilities.telemetry_channel(payload.semantic)
    if telemetry is None:
        raise ProtocolError("payload has no telemetry declaration")
    if payload.semantic is TelemetrySemantic.FORCE and (
        payload.tactile or payload.sensors
    ):
        if payload.sensors:
            if payload.tactile:
                raise ProtocolError(
                    "force payload cannot mix tactile matrices and sensors"
                )
            if len(telemetry.shape) != 1 or telemetry.shape[0] != len(
                telemetry.channels
            ):
                raise ProtocolError(
                    "descriptor tactile capability must declare sensor count"
                )
            if len(payload.sensors) != telemetry.shape[0]:
                raise ProtocolError("tactile sensor count does not match capability")
            expected_selectors = tuple(range(1, len(payload.sensors) + 1))
            if (
                tuple(sensor.metadata.selected_sensor for sensor in payload.sensors)
                != expected_selectors
            ):
                raise ProtocolError("tactile sensor selectors are not ordered")
            if (
                tuple(sensor.metadata.sensor_name for sensor in payload.sensors)
                != telemetry.channels
            ):
                raise ProtocolError("tactile sensor names do not match capability")
            if not any(sensor.metadata.available for sensor in payload.sensors):
                raise ProtocolError("tactile payload has no available sensor")
            if any(
                sensor.metadata.available
                and len(sensor.raw_data) != sensor.metadata.total_data_length
                for sensor in payload.sensors
            ):
                raise ProtocolError(
                    "tactile sensor data length does not match metadata"
                )
            return
        expected = telemetry.shape
        if telemetry.max_matrix_cells is not None:
            if len(payload.tactile) != len(telemetry.channels):
                raise ProtocolError("tactile sensor count does not match capability")
            for channel, matrix in zip(
                telemetry.channels, payload.tactile, strict=True
            ):
                if (
                    matrix.name != channel
                    or matrix.rows * matrix.columns > telemetry.max_matrix_cells
                ):
                    raise ProtocolError("tactile matrix exceeds declared capacity")
            return
        if len(expected) != 3 or len(payload.tactile) != expected[0]:
            raise ProtocolError("tactile payload does not match declared shape")
        for channel, matrix in zip(telemetry.channels, payload.tactile, strict=True):
            if (
                matrix.name != channel
                or matrix.rows != expected[1]
                or matrix.columns != expected[2]
            ):
                raise ProtocolError("tactile matrix does not match capability")
        return
    expected_values = math.prod(telemetry.shape)
    if len(payload.raw) != expected_values:
        raise ProtocolError(
            f"{payload.semantic.value} returned {len(payload.raw)} values; "
            f"expected {expected_values}"
        )


def payload_within_range(
    payload: SamplePayload, capabilities: DeviceCapabilities
) -> bool:
    """Preserve out-of-range evidence while deriving one metadata flag."""

    return sample_within_range(payload, capabilities)


def snapshot_with_generation(
    snapshot: HandSnapshot, generation: int, captured_at: float
) -> HandSnapshot:
    return HandSnapshot(
        captured_at=captured_at,
        snapshot_sequence=snapshot.snapshot_sequence + 1,
        connection_generation=generation,
    )


def invalidate_snapshot(
    snapshot: HandSnapshot, *, generation: int, captured_at: float
) -> HandSnapshot:
    return snapshot_with_generation(snapshot, generation, captured_at)
