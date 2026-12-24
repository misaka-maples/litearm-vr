"""A30 preview: twenty-one installed joints in a thirty-six-slot object."""

from dataclasses import replace

from ...api.commands import AckSupport
from ...api.enums import Confidence, HandSide, JointMotionType
from ..ranges import PercentMapping
from ..types import (
    CommandSemantic,
    DeviceCapabilities,
    JointCapability,
    OperationCapabilities,
    TelemetrySemantic,
)
from ._common import U8_RANGE, command, telemetry
from ._hop import shared_capabilities

# Physical SI order from the preview workbook. The user confirmed the matrix
# with 21 installed joints: only the thumb roll axis is present.
PHYSICAL_JOINT_NAMES = (
    "thumb_roll",
    "index_roll",
    "middle_roll",
    "ring_roll",
    "pinky_roll",
    "thumb_yaw",
    "index_yaw",
    "middle_yaw",
    "ring_yaw",
    "pinky_yaw",
    "thumb_cmc",
    "index_mcp",
    "middle_mcp",
    "ring_mcp",
    "pinky_mcp",
    "thumb_mcp",
    "index_pip",
    "middle_pip",
    "ring_pip",
    "pinky_pip",
    "thumb_ip",
    "index_dip",
    "middle_dip",
    "ring_dip",
    "pinky_dip",
    "wrist_roll",
    "wrist_yaw",
    "wrist_pitch",
    "palm_roll",
    "palm_yaw",
    "palm_pitch",
    "reserve_1",
    "reserve_2",
    "reserve_3",
    "reserve_4",
    "reserve_5",
)


INSTALLED_JOINT_NAMES = (PHYSICAL_JOINT_NAMES[0], *PHYSICAL_JOINT_NAMES[5:25])


def declared_capabilities(side: HandSide) -> DeviceCapabilities:
    """Declare preview objects with confirmed Celsius temperature units."""
    joint_names = INSTALLED_JOINT_NAMES
    joints = tuple(
        JointCapability(
            index=index,
            name=name,
            motion_type=JointMotionType.ROLL
            if name.endswith("_roll")
            else JointMotionType.ROTATION
            if name.endswith("_yaw")
            else JointMotionType.UNKNOWN
            if name.startswith(("reserve_", "palm_", "wrist_"))
            else JointMotionType.FLEXION,
            raw_angle_range=U8_RANGE,
            percent_mapping=PercentMapping(
                raw_at_zero=0,
                raw_at_hundred=255,
                zero_label="raw_min",
                hundred_label="raw_max",
                confidence=Confidence.DOCUMENTED,
            ),
        )
        for index, name in enumerate(joint_names)
    )
    encoding = "u8_v36_object"
    profile = shared_capabilities(
        "A30",
        side,
        joints,
        raw_encoding=encoding,
        addressing_note=(
            "A30 preview requires explicit HOP standard request ID; "
            "response=request|0x400. CAN FD or classic CAN; BRS defaults off. "
            "Bitrates must match the device; the preview specifies no defaults."
        ),
    )
    extra_commands = tuple(
        command(
            semantic,
            joint_names,
            U8_RANGE,
            encoding,
            raw_unit=None,
            ack_support=AckSupport.SUPPORTED,
        )
        for semantic in (
            CommandSemantic.VOLTAGE_LIMITS,
            CommandSemantic.TEMPERATURE_LIMITS,
        )
    )
    extra_telemetry = tuple(
        telemetry(
            semantic,
            joint_names,
            encoding,
            shape=(len(joints),),
            raw_range=U8_RANGE,
            raw_unit=None,
            recommended_hz=1,
            stale_after_s=3,
            estimated_transaction_s=0.004,
            device_measured=False,
        )
        for semantic in (
            TelemetrySemantic.CONFIGURED_ANGLES,
            TelemetrySemantic.VOLTAGE_LIMITS,
            TelemetrySemantic.TEMPERATURE_LIMITS,
        )
    )
    return replace(
        profile,
        commands=tuple(
            replace(
                item,
                raw_unit="degree_celsius"
                if item.semantic is CommandSemantic.TEMPERATURE_LIMITS
                else "count",
                raw_scale_note=None,
                unit_confidence=Confidence.DOCUMENTED,
            )
            for item in (*profile.commands, *extra_commands)
        ),
        telemetry=tuple(
            item
            if item.semantic is TelemetrySemantic.FORCE
            else replace(
                item,
                raw_encoding=encoding,
                raw_unit="degree_celsius"
                if item.semantic
                in (
                    TelemetrySemantic.TEMPERATURES,
                    TelemetrySemantic.TEMPERATURE_LIMITS,
                )
                else "count",
                raw_scale_note=None,
                unit_confidence=Confidence.DOCUMENTED,
            )
            for item in (*profile.telemetry, *extra_telemetry)
        ),
        transport=replace(profile.transport, nominal_bitrate=None),
        operations=OperationCapabilities(
            read_stall_protection=True, write_stall_protection=True
        ),
    )
