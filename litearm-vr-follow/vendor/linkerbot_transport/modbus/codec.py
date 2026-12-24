"""Model-independent Modbus RTU register requests and response framing."""

from __future__ import annotations

import math
import struct
from dataclasses import dataclass

from ..errors import DeviceFaultError, ValidationError


def _integer(value: object, name: str, minimum: int, maximum: int) -> None:
    if type(value) is not int or not minimum <= value <= maximum:
        raise ValidationError(f"{name} must be an int within {minimum}..{maximum}")


@dataclass(frozen=True, slots=True)
class ModbusRouteKey:
    """One slave on a physical RTU bus, independent of model or hand side."""

    slave_id: int

    def __post_init__(self) -> None:
        _integer(self.slave_id, "slave_id", 1, 247)


@dataclass(frozen=True, slots=True)
class ModbusRequest:
    """One unicast register operation; addresses are zero-based wire addresses.

    Standard Modbus limits are enforced here. Device profiles may impose lower
    limits. No automatic retry is performed, including for writes that time out.
    """

    slave_id: int
    function: int
    address: int
    count: int = 1
    values: tuple[int, ...] = ()
    response_timeout_s: float = 0.2

    def __post_init__(self) -> None:
        _integer(self.slave_id, "slave_id", 1, 247)
        _integer(self.function, "function", 0, 255)
        if self.function not in (0x03, 0x04, 0x06, 0x10):
            raise ValidationError("supported functions are 0x03, 0x04, 0x06, 0x10")
        _integer(self.address, "address", 0, 65535)
        maximum = 125 if self.function in (0x03, 0x04) else 123
        _integer(self.count, "count", 1, maximum)
        if self.address + self.count > 65536:
            raise ValidationError("register range exceeds address space")
        if not isinstance(self.values, tuple):
            raise ValidationError("values must be a tuple")
        for value in self.values:
            _integer(value, "register value", 0, 65535)
        if self.function in (0x03, 0x04):
            if self.values:
                raise ValidationError("read requests cannot contain values")
        elif len(self.values) != self.count:
            raise ValidationError("write values must match count")
        if self.function == 0x06 and self.count != 1:
            raise ValidationError("function 0x06 writes exactly one register")
        if (
            isinstance(self.response_timeout_s, bool)
            or not isinstance(self.response_timeout_s, (int, float))
            or not math.isfinite(self.response_timeout_s)
            or self.response_timeout_s <= 0
        ):
            raise ValidationError("response_timeout_s must be finite and positive")

    @property
    def route_key(self) -> ModbusRouteKey:
        return ModbusRouteKey(self.slave_id)


class ModbusExceptionError(DeviceFaultError):
    """A CRC-valid exception response, retaining the numeric device code."""

    def __init__(self, slave_id: int, function: int, exception_code: int) -> None:
        self.slave_id = slave_id
        self.function = function
        self.exception_code = exception_code
        super().__init__(
            f"Modbus slave {slave_id}: function 0x{function:02X} "
            f"exception 0x{exception_code:02X}"
        )


@dataclass(frozen=True, slots=True)
class ModbusResponse:
    """A validated reply associated with the local request that owned the bus.

    The request association is local metadata, not an on-wire transaction ID.
    A write reply acknowledges registers; it never reports actual joint state.
    """

    request: ModbusRequest
    frame: bytes
    registers: tuple[int, ...] = ()
    exception_code: int | None = None

    @property
    def route_key(self) -> ModbusRouteKey:
        return self.request.route_key

    def raise_for_exception(self) -> None:
        if self.exception_code is not None:
            raise ModbusExceptionError(
                self.request.slave_id, self.request.function, self.exception_code
            )


def crc16(data: bytes) -> int:
    """Return CRC-16/MODBUS (initial 0xFFFF, reflected polynomial 0xA001)."""

    crc = 0xFFFF
    for value in data:
        crc ^= value
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return crc


def encode_request(request: ModbusRequest) -> bytes:
    if not isinstance(request, ModbusRequest):
        raise ValidationError("message must be ModbusRequest")
    payload = struct.pack(
        ">BBHH",
        request.slave_id,
        request.function,
        request.address,
        request.values[0] if request.function == 0x06 else request.count,
    )
    if request.function == 0x10:
        payload += bytes((request.count * 2,)) + struct.pack(
            f">{request.count}H", *request.values
        )
    return payload + crc16(payload).to_bytes(2, "little")


def decode_response(request: ModbusRequest, frame: bytes) -> ModbusResponse | None:
    """Return a matching CRC-valid reply, or None for corrupt/unrelated bytes."""

    if len(frame) < 5 or crc16(frame[:-2]) != int.from_bytes(frame[-2:], "little"):
        return None
    if frame[0] != request.slave_id:
        return None
    if frame[1] == request.function | 0x80:
        if len(frame) == 5:
            return ModbusResponse(request, frame, exception_code=frame[2])
        return None
    if frame[1] != request.function:
        return None
    if request.function in (0x03, 0x04):
        if len(frame) != 5 + request.count * 2 or frame[2] != request.count * 2:
            return None
        return ModbusResponse(
            request, frame, struct.unpack(f">{request.count}H", frame[3:-2])
        )
    expected = encode_request(request)
    if request.function == 0x06:
        return ModbusResponse(request, frame) if frame == expected else None
    if len(frame) == 8 and frame[:6] == expected[:6]:
        return ModbusResponse(request, frame)
    return None


class RTUResponseFramer:
    """Bounded incremental parser tolerant of partial reads and line noise.

    Supply the current request to preserve incomplete matching responses:
    register data can itself contain CRC-valid frame-shaped byte sequences.
    """

    def __init__(self) -> None:
        self._buffer = bytearray()

    def feed(
        self, data: bytes, *, request: ModbusRequest | None = None
    ) -> tuple[bytes, ...]:
        self._buffer.extend(data)
        frames: list[bytes] = []
        while len(self._buffer) >= 5:
            for offset in range(len(self._buffer) - 4):
                if not 1 <= self._buffer[offset] <= 247:
                    continue
                function = self._buffer[offset + 1]
                if request is not None and (
                    self._buffer[offset] != request.slave_id
                    or function not in (request.function, request.function | 0x80)
                ):
                    continue
                if function in (0x03, 0x04):
                    count = self._buffer[offset + 2]
                    if count == 0 or count > 250 or count % 2:
                        continue
                    if request is not None and count != request.count * 2:
                        continue
                    size = 5 + count
                elif function in (0x06, 0x10):
                    size = 8
                elif function in (0x83, 0x84, 0x86, 0x90):
                    size = 5
                else:
                    continue
                if len(self._buffer) - offset < size:
                    if request is not None:
                        # Once an expected header starts, wait for its payload
                        # and CRC rather than extracting frames from its data.
                        del self._buffer[:offset]
                        return tuple(frames)
                    continue
                candidate = bytes(self._buffer[offset : offset + size])
                if crc16(candidate[:-2]) != int.from_bytes(candidate[-2:], "little"):
                    continue
                frames.append(candidate)
                del self._buffer[: offset + size]
                break
            else:
                break
        # Keep only enough bytes for one incomplete maximum-sized RTU ADU.
        if len(self._buffer) > 254:
            del self._buffer[:-254]
        return tuple(frames)
