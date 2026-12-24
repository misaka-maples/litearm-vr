"""L30 joint ranges and units for versions with torque control."""

from collections.abc import Iterator
from dataclasses import replace

from ...api.commands import AckSupport
from ...api.enums import (
    Confidence,
    HandSide,
    JointMotionType,
    ProtocolKind,
    ReadMode,
    TransportKind,
)
from ..ranges import NumericRange
from ..types import (
    CommandSemantic,
    DeviceCapabilities,
    OperationCapabilities,
    TelemetryCapability,
    TelemetrySemantic,
)
from ._common import angle_command, command, identity, joint, telemetry, transport
from .l30 import declared_capabilities as base_capabilities

# Bounds are software limits from L30Hand::get*RangeRaw(), not mechanical stops.
_THUMB_MAXIMA = (1000, 1500, 1000, 900)
_SPEED = NumericRange(0, 150, integer_only=True, step=1)
_TORQUE = NumericRange(-2047, 2047, integer_only=True, step=1)
_V6_SPEED = "V6: 0.732 rpm/count; the SDK reports raw counts"
_V6_CURRENT = "V6: 6.5 mA/count; the SDK reports raw counts"


def _queries(shared: DeviceCapabilities) -> Iterator[TelemetryCapability]:
    for item in shared.telemetry:
        if item.semantic is TelemetrySemantic.MEASURED_SPEEDS:
            # Signed speed feedback is not restricted to the legacy write range.
            yield replace(
                item,
                raw_range=NumericRange(-32767, 32767, integer_only=True, step=1),
                raw_scale_note=_V6_SPEED,
            )
        elif item.semantic is TelemetrySemantic.CURRENTS:
            yield replace(item, raw_scale_note=_V6_CURRENT)
        elif item.semantic in {
            TelemetrySemantic.ANGLES,
            TelemetrySemantic.FORCE,
            TelemetrySemantic.TEMPERATURES,
            TelemetrySemantic.FAULTS,
        }:
            yield item


def declared_capabilities(side: HandSide) -> DeviceCapabilities:
    """Reuse the common joint order and sensor layout, not the command semantics."""
    shared = base_capabilities(side)
    axes = []
    for item in shared.joints:
        bounds = item.raw_angle_range
        if item.index < len(_THUMB_MAXIMA):
            bounds = replace(bounds, maximum=_THUMB_MAXIMA[item.index])
        flexion = item.motion_type is JointMotionType.FLEXION
        # The wire vector is right-hand oriented; the controller handles mirroring.
        # Only flexion has a documented physical direction on this revision.
        axes.append(
            joint(
                item.index,
                item.name,
                item.motion_type,
                bounds,
                raw_at_zero=bounds.maximum if flexion else bounds.minimum,
                raw_at_hundred=bounds.minimum if flexion else bounds.maximum,
                zero_label="flexed" if flexion else "raw_min",
                hundred_label="extended" if flexion else "raw_max",
                confidence=Confidence.DOCUMENTED,
            )
        )
    joints = tuple(axes)
    names = shared.joint_names
    settings = (
        (
            CommandSemantic.SPEEDS,
            TelemetrySemantic.CONFIGURED_SPEEDS,
            _SPEED,
            _V6_SPEED,
        ),
        (
            CommandSemantic.TORQUES,
            TelemetrySemantic.CONFIGURED_TORQUES,
            _TORQUE,
            _V6_CURRENT,
        ),
    )
    # The firmware's 0x02 torque command is not a current limit.
    # Neither setting is a measured value: only an acknowledged write fills it.
    return DeviceCapabilities(
        identity=identity(
            "L30",
            side,
            supported_fields=(
                "product_code",
                "reported_side",
                "pcb_version",
                "firmware_version",
                "mechanical_version",
            ),
        ),
        protocol=ProtocolKind.L30_Z,
        joints=joints,
        commands=(
            angle_command(joints, "i16_be", ack_support=AckSupport.SUPPORTED),
            *(
                command(
                    semantic,
                    names,
                    bounds,
                    "i16_be",
                    raw_unit="count",
                    raw_scale_note=note,
                    unit_confidence=Confidence.DOCUMENTED,
                    ack_support=AckSupport.SUPPORTED,
                )
                for semantic, _, bounds, note in settings
            ),
        ),
        telemetry=(
            *_queries(shared),
            *(
                telemetry(
                    semantic,
                    names,
                    "i16_be",
                    shape=(len(names),),
                    raw_range=bounds,
                    raw_unit="count",
                    raw_scale_note=note,
                    unit_confidence=Confidence.DOCUMENTED,
                    recommended_hz=0,
                    stale_after_s=1,
                    estimated_transaction_s=0,
                    read_mode=ReadMode.COMMAND_CACHE,
                    device_measured=False,
                    device_queried=False,
                )
                for _, semantic, bounds, note in settings
            ),
        ),
        stall_protection=None,
        transport=transport(TransportKind.CAN_FD),
        operations=OperationCapabilities(
            enable=True,
            disable=True,
            acknowledged_operations=("enable", "disable"),
        ),
    )
