"""O6 RS485 V1.0 documented capabilities, independent of CAN semantics."""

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
from .o6 import declared_capabilities as classic_capabilities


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
    note = "RS485 raw counts; no physical conversion or mode switching is specified"
    vectors = (
        (TelemetrySemantic.ANGLES, U8_RANGE, 20),
        (TelemetrySemantic.TORQUES, U8_RANGE, 1),
        (TelemetrySemantic.MEASURED_SPEEDS, U8_RANGE, 5),
        (TelemetrySemantic.TEMPERATURES, NumericRange(0, 70, integer_only=True), 1),
        (TelemetrySemantic.FAULTS, None, 5),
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
                "mechanical_version",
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
                for semantic in (CommandSemantic.TORQUES, CommandSemantic.SPEEDS)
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
                    raw_scale_note="Raw RS485 error codes; bit meanings are undocumented"
                    if semantic is TelemetrySemantic.FAULTS
                    else note,
                    recommended_hz=hz,
                    stale_after_s=max(0.2, 2 / hz),
                    estimated_transaction_s=0.012,
                )
                for semantic, limits, hz in vectors
            ),
            replace(
                telemetry(
                    TelemetrySemantic.FORCE,
                    ("thumb", "index", "middle", "ring", "pinky"),
                    encoding,
                    shape=(5,),
                    raw_range=U8_RANGE,
                    raw_unit="count",
                    raw_scale_note="Raw tactile counts; geometry is queried per finger; no force calibration",
                    recommended_hz=2,
                    stale_after_s=1,
                    estimated_transaction_s=0.2,
                    payload_projection=SampleProjection.TACTILE_MATRIX,
                ),
                # A bound from two nonzero 4-bit dimensions, not native geometry.
                max_matrix_cells=225,
            ),
        ),
        transport=TransportCapability(
            kind=TransportKind.RS485,
            nominal_bitrate=115200,
            data_bitrate=None,
            addressing_note="Modbus RTU 115200 8N1; right slave 39, left 40; FC04/FC16",
        ),
        stall_protection=None,
        operations=OperationCapabilities(),
    )
