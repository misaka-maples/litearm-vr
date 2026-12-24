"""L6 RS485 V1.0.0 profile, without inheriting CAN control or unit semantics."""

from dataclasses import replace

from ...api.commands import AckSupport
from ...api.enums import (
    Confidence,
    HandSide,
    ProtocolKind,
    SampleProjection,
    TransportKind,
)
from ..ranges import NumericRange
from ..types import (
    CommandSemantic,
    DeviceCapabilities,
    OperationCapabilities,
    TelemetrySemantic,
    TransportCapability,
)
from ._common import U8_RANGE, angle_command, command, telemetry
from .l6 import declared_capabilities as classic_capabilities


def declared_capabilities(side: HandSide) -> DeviceCapabilities:
    classic = classic_capabilities(side)
    joints = tuple(
        replace(
            joint,
            percent_mapping=replace(
                joint.percent_mapping,
                confidence=Confidence.DOCUMENTED,
                zero_label="toward_palm" if joint.index == 1 else "flexed",
                hundred_label="away_from_palm" if joint.index == 1 else "extended",
            ),
            physical_angle_mapping=None,
        )
        for joint in classic.joints
        if joint.percent_mapping is not None
    )
    names = tuple(j.name for j in joints)
    encoding = "uint16_be_u8_range"
    raw_note = "RS485 raw counts; no physical conversion is specified"
    settings = (
        (CommandSemantic.SPEEDS, raw_note),
        (
            CommandSemantic.TORQUES,
            "Raw torque target; units and mode switching are unspecified for RS485",
        ),
        (CommandSemantic.STALL_THRESHOLDS, raw_note),
        (
            CommandSemantic.STALL_HOLD_TORQUES,
            "Raw output torque after a detected stall; not hold current",
        ),
        (
            CommandSemantic.STALL_DETECTION_TIMES,
            "Larger values wait longer; raw 0 DISABLES stall protection; time unit unknown",
        ),
    )
    vectors = (
        (TelemetrySemantic.ANGLES, U8_RANGE, 20, True),
        (TelemetrySemantic.MEASURED_SPEEDS, U8_RANGE, 5, True),
        (TelemetrySemantic.CONFIGURED_SPEEDS, U8_RANGE, 1, False),
        (TelemetrySemantic.CONFIGURED_ANGLES, U8_RANGE, 1, False),
        (TelemetrySemantic.CONFIGURED_TORQUES, U8_RANGE, 1, False),
        (TelemetrySemantic.TORQUES, U8_RANGE, 1, True),
        (
            TelemetrySemantic.TEMPERATURES,
            NumericRange(0, 88, integer_only=True),
            1,
            True,
        ),
        (TelemetrySemantic.CURRENTS, U8_RANGE, 5, True),
        (TelemetrySemantic.FAULTS, None, 5, True),
        (TelemetrySemantic.STALL_THRESHOLDS, U8_RANGE, 1, False),
        (TelemetrySemantic.STALL_DETECTION_TIMES, U8_RANGE, 1, False),
        (TelemetrySemantic.STALL_HOLD_TORQUES, U8_RANGE, 1, False),
    )
    return replace(
        classic,
        protocol=ProtocolKind.MODBUS_RTU,
        identity=replace(
            classic.identity,
            supported_fields=(
                "serial_number",
                "pcb_version",
                "firmware_version",
                "reported_side",
                "degrees_of_freedom",
                "hand_version",
                "serial_number_parts",
                "identification_method",
            ),
            protocol_name="modbus_rtu",
        ),
        joints=joints,
        commands=(
            replace(
                angle_command(joints, encoding, ack_support=AckSupport.SUPPORTED),
                unit_confidence=Confidence.DOCUMENTED,
            ),
            *(
                command(
                    semantic,
                    names,
                    U8_RANGE,
                    encoding,
                    raw_unit="count",
                    raw_scale_note=note,
                    ack_support=AckSupport.SUPPORTED,
                )
                for semantic, note in settings
            ),
        ),
        telemetry=(
            *(
                telemetry(
                    semantic,
                    names,
                    "uint16_be" if limits is None else encoding,
                    shape=(6,),
                    raw_range=limits,
                    raw_unit=None if semantic is TelemetrySemantic.FAULTS else "count",
                    raw_scale_note=(
                        "Raw RS485 error codes; bit meanings are undocumented"
                        if semantic is TelemetrySemantic.FAULTS
                        else "Raw time setting; 0 disables stall protection; no time unit specified"
                        if semantic is TelemetrySemantic.STALL_DETECTION_TIMES
                        else raw_note
                    ),
                    recommended_hz=hz,
                    stale_after_s=max(0.2, 2 / hz),
                    estimated_transaction_s=0.012,
                    device_measured=measured,
                )
                for semantic, limits, hz, measured in vectors
            ),
            replace(
                telemetry(
                    TelemetrySemantic.FORCE,
                    ("thumb", "index", "middle", "ring", "pinky"),
                    encoding,
                    shape=(5,),
                    raw_range=U8_RANGE,
                    raw_unit="count",
                    raw_scale_note="Raw tactile counts; no force calibration specified",
                    recommended_hz=5,
                    stale_after_s=0.5,
                    estimated_transaction_s=0.15,
                    payload_projection=SampleProjection.TACTILE_MATRIX,
                ),
                max_matrix_cells=72,
            ),
        ),
        transport=TransportCapability(
            kind=TransportKind.RS485,
            nominal_bitrate=115200,
            data_bitrate=None,
            addressing_note="Modbus RTU 115200 8N1; default right slave 39, left 40; explicit ID required",
        ),
        # The documented stall output is torque, not the CAN hold-current field.
        stall_protection=None,
        operations=OperationCapabilities(write_stall_protection=True),
    )
