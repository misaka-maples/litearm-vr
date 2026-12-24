"""L30 CAN FD identifiers, transaction bytes and response lengths."""

from __future__ import annotations

from linkerbot_transport import CANRouteKey
from linkerbot_transport.canfd import CANFDMessage

from ...api.errors import DeviceFaultError, ProtocolError

RESPONSE_BIT = 1 << 26
_WRITE_BIT = 1 << 25

POSITION = 0x01
TORQUE = 0x02
SPEED = 0x05
ENABLE = 0x08
TEMPERATURE = 0x33
FAULT = 0x35
CURRENT = 0x36
FINGERS = (0xB1, 0xB2, 0xB3, 0xB4, 0xB5)
PRODUCT_CODE = 0xC0
VERSION = 0xC1
DEVICE_ADDRESS = 0xC3

_STATUS = {
    0x01: "hand side not configured",
    0x02: "motor disabled",
    0x03: "zero point not calibrated",
    0xF0: "motor read failed",
}


def _request_id(node_id: int, command: int, write: bool) -> int:
    if type(node_id) is not int or not 1 <= node_id <= 31:
        raise ProtocolError("L30 node_id must be within 1..31")
    if type(command) is not int or not 0 <= command <= 0xFF or type(write) is not bool:
        raise ProtocolError("L30 requires a byte command and boolean write flag")
    # Priority and subcommand are zero for every supported object.
    return (node_id << 20) | (command << 12) | (_WRITE_BIT if write else 0)


def response_route(node_id: int, command: int, *, write: bool = False) -> CANRouteKey:
    """Replies keep the device ID, command and R/W bit and set bit 26."""
    return CANRouteKey(
        arbitration_id=RESPONSE_BIT | _request_id(node_id, command, write),
        is_extended_id=True,
    )


def build_request(
    node_id: int,
    command: int,
    *,
    counter: int = 0,
    write: bool = False,
    payload: bytes = b"",
) -> CANFDMessage:
    """Encode one single-frame request. The transport pads the chosen DLC."""
    if type(counter) is not int or not 0 <= counter <= 15:
        raise ProtocolError("L30 frame counter must be within 0..15")
    if not isinstance(payload, bytes) or len(payload) > 62 or bool(payload) != write:
        raise ProtocolError("invalid L30 request payload")
    return CANFDMessage(
        arbitration_id=_request_id(node_id, command, write),
        data=bytes((len(payload), counter << 4)) + payload,
        is_extended_id=True,
    )


def response_data(
    message: object,
    request: CANFDMessage,
    *,
    fragmented: bool = False,
) -> tuple[int, bytes] | None:
    """Keep the full transaction control byte alongside the unpadded payload."""
    if (
        not isinstance(message, CANFDMessage)
        or not message.is_extended_id
        or message.arbitration_id != (request.arbitration_id | RESPONSE_BIT)
    ):
        return None
    data = message.data
    # A stale ACK for the same command cannot complete or fail the next write.
    if (
        request.arbitration_id & _WRITE_BIT
        and len(data) >= 2
        and data[1] >> 4 != request.data[1] >> 4
    ):
        return None
    if len(data) < 3 or not 1 <= data[0] <= len(data) - 2:
        raise ProtocolError("L30 response length must include status and fit the frame")
    if data[2]:
        reason = _STATUS.get(data[2], "unknown device status")
        raise DeviceFaultError(f"L30 status 0x{data[2]:02X}: {reason}")
    # The upper nibble is a running frame count (it may change across fragments).
    control = data[1] & 0x0F
    # V6.1.5 uses 4/5 for the two fingertip fragments; the spec shows 8/9.
    if control not in ((4, 5, 8, 9) if fragmented else (0,)):
        raise ProtocolError(f"invalid L30 transaction control 0x{data[1]:02X}")
    return data[1], data[3 : 2 + data[0]]
