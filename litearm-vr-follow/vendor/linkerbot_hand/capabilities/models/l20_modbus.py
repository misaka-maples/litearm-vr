"""Documented L20 V10/V11 Modbus profile, with raw protocol units."""

from dataclasses import replace

from ...api.commands import AckSupport
from ...api.enums import (
    Confidence,
    HandSide,
    ProtocolKind,
    ReadMode,
    SampleProjection,
    TransportKind,
)
from ..ranges import PercentMapping
from ..types import (
    CommandSemantic,
    DeviceCapabilities,
    OperationCapabilities,
    TelemetrySemantic,
    TransportCapability,
)
from ._common import U8_RANGE, command
from ._common import telemetry as raw_telemetry
from .l20 import declared_capabilities as classic_capabilities


def declared_capabilities(side: HandSide) -> DeviceCapabilities:
    classic = classic_capabilities(side)
    # Normalize the documented protocol range without inheriting CAN physical
    # calibration or direction labels: thumb range/direction evidence conflicts.
    joints = tuple(
        replace(
            joint,
            percent_mapping=PercentMapping(
                raw_at_zero=0,
                raw_at_hundred=255,
                zero_label="protocol_minimum",
                hundred_label="protocol_maximum",
                confidence=Confidence.DOCUMENTED,
            ),
            physical_angle_mapping=None,
        )
        for joint in classic.joints
    )
    names = tuple(joint.name for joint in joints)
    encoding = "uint16_be_u8_range"
    commands = tuple(
        replace(
            command,
            raw_encoding="uint16_be_u8_range",
            ack_support=AckSupport.SUPPORTED,
            returns_current_state=False,
            percent_mappings=tuple(joint.percent_mapping for joint in joints)
            if command.semantic is CommandSemantic.ANGLES
            else None,
            raw_scale_note=(
                "0..100% normalizes protocol counts 0..255; physical direction "
                "and radians are unverified"
            )
            if command.semantic is CommandSemantic.ANGLES
            else command.raw_scale_note,
            unit_confidence=Confidence.DOCUMENTED
            if command.semantic is CommandSemantic.ANGLES
            else Confidence.UNKNOWN,
        )
        for command in classic.commands
        if command.semantic
        in (
            CommandSemantic.ANGLES,
            CommandSemantic.SPEEDS,
            CommandSemantic.CURRENT_LIMITS,
        )
    )
    telemetry = tuple(
        replace(
            channel,
            read_mode=ReadMode.QUERY,
            raw_encoding="uint16_be"
            if channel.semantic is TelemetrySemantic.FORCE
            else "uint16_be_u8_range",
            raw_range=None
            if channel.semantic is TelemetrySemantic.FORCE
            else channel.raw_range,
            raw_unit="count"
            if channel.semantic is not TelemetrySemantic.FAULTS
            else None,
            raw_scale_note="Modbus raw counts; physical units are unverified",
            unit_confidence=Confidence.UNKNOWN,
            recommended_hz=5
            if channel.semantic is TelemetrySemantic.FORCE
            else min(channel.recommended_hz, 20),
            estimated_transaction_s=0.15
            if channel.semantic is TelemetrySemantic.FORCE
            else 0.012,
            stale_after_s=0.5
            if channel.semantic is TelemetrySemantic.FORCE
            else max(channel.stale_after_s, 0.2),
            # A capacity, not a claim that every sensor is 12x6. Each returned
            # TactileMatrix carries the actual device-reported geometry.
            shape=(5,)
            if channel.semantic is TelemetrySemantic.FORCE
            else channel.shape,
            payload_projection=SampleProjection.TACTILE_MATRIX
            if channel.semantic is TelemetrySemantic.FORCE
            else channel.payload_projection,
            force_fields=("fn",)
            if channel.semantic is TelemetrySemantic.FORCE
            else channel.force_fields,
            max_matrix_cells=96
            if channel.semantic is TelemetrySemantic.FORCE
            else None,
        )
        for channel in classic.telemetry
    )
    configured_speeds = replace(
        next(c for c in telemetry if c.semantic is TelemetrySemantic.MEASURED_SPEEDS),
        semantic=TelemetrySemantic.CONFIGURED_SPEEDS,
        device_measured=False,
    )
    extra_commands = tuple(
        command(
            semantic,
            channels,
            U8_RANGE,
            encoding,
            raw_unit="count",
            raw_scale_note="Raw Modbus setting; physical units and persistence are unverified",
            ack_support=AckSupport.SUPPORTED,
        )
        for semantic, channels in (
            (CommandSemantic.TORQUES, names),
            (CommandSemantic.TEMPERATURE_LIMITS, names),
        )
    )
    vectors = tuple(
        raw_telemetry(
            semantic,
            names,
            encoding,
            shape=(16,),
            raw_range=U8_RANGE,
            raw_unit="count",
            raw_scale_note="Modbus raw counts; physical units are unverified",
            recommended_hz=1,
            stale_after_s=3,
            estimated_transaction_s=0.012,
            device_measured=measured,
        )
        for semantic, measured in (
            (TelemetrySemantic.TORQUES, True),
            (TelemetrySemantic.CONFIGURED_ANGLES, False),
            (TelemetrySemantic.CONFIGURED_TORQUES, False),
            (TelemetrySemantic.CURRENT_LIMITS, False),
            (TelemetrySemantic.TEMPERATURE_LIMITS, False),
        )
    )
    force = tuple(
        raw_telemetry(
            semantic,
            ("thumb", "index", "middle", "ring", "pinky"),
            encoding,
            shape=(5,),
            raw_range=U8_RANGE,
            raw_unit="count",
            raw_scale_note="One raw sensor scalar per finger; not computed from the matrix; physical units are unverified",
            recommended_hz=5,
            stale_after_s=0.5,
            estimated_transaction_s=0.012,
            force_fields=(field,),
        )
        for semantic, field in (
            (TelemetrySemantic.FORCE_FNS, "fns"),
            (TelemetrySemantic.FORCE_FTS, "fts"),
            (TelemetrySemantic.FORCE_FDS, "fds"),
            (TelemetrySemantic.FORCE_PX, "px"),
        )
    )
    return replace(
        classic,
        protocol=ProtocolKind.MODBUS_RTU,
        identity=replace(
            classic.identity,
            supported_fields=(
                "pcb_version",
                "firmware_version",
                "mechanical_version",
                "identification_method",
            ),
            protocol_name="modbus_rtu",
        ),
        joints=joints,
        commands=(*commands, *extra_commands),
        telemetry=(*telemetry, configured_speeds, *vectors, *force),
        transport=TransportCapability(
            kind=TransportKind.RS485,
            nominal_bitrate=115200,
            data_bitrate=None,
            addressing_note="Modbus RTU, 8N1; explicit port and slave ID 1..247",
        ),
        operations=OperationCapabilities(
            clear_faults=True,
            acknowledged_operations=("clear_faults",),
        ),
    )
