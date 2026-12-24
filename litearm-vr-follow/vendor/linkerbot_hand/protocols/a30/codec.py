"""A30 preview physical slots and model-specific fault interpretation."""

from typing import ClassVar

from ...api._readings import JointFaultStatus
from ...api.errors import ProtocolError
from ...capabilities.models.a30 import PHYSICAL_JOINT_NAMES

# Physical SI order from the workbook, not O30's compact V25 layout.
JOINT_NAMES = PHYSICAL_JOINT_NAMES
WIRE_SLOT_COUNT = len(JOINT_NAMES)


class A30FaultStatus(JointFaultStatus):
    """A30 defines bit 5 as actuator reconnection; bit 4 remains reserved."""

    __slots__ = ()
    label = "A30"
    reserved_mask = 0x10
    bits: ClassVar[dict[str, tuple[int, str]]] = {
        **JointFaultStatus.bits,
        "actuator_reconnected": (0x20, "Actuator reconnected (unstable communication)"),
    }


def decode_fault_statuses(raw: tuple[int, ...]) -> tuple[A30FaultStatus, ...]:
    if any(type(value) is not int or not 0 <= value <= 255 for value in raw):
        raise ProtocolError("A30 faults require unsigned bytes")
    return tuple(A30FaultStatus(value) for value in raw)


def wire_slots(names: tuple[str, ...]) -> tuple[int, ...]:
    """Resolve installed joint names without borrowing another model's mapping."""
    try:
        return tuple(JOINT_NAMES.index(name) for name in names)
    except ValueError as error:
        raise ProtocolError("A30 profile contains an unknown joint") from error
