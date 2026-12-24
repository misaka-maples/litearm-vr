"""L30 identity, queries and acknowledged writes for torque control."""

from __future__ import annotations

from collections.abc import Callable, Hashable
from dataclasses import replace
from itertools import count
from struct import Struct

from linkerbot_transport import CANRouteKey
from linkerbot_transport.canfd import CANFDMessage

from ...api._readings import L30FaultStatus, RawNumber
from ...api.enums import DataOrigin, HandSide, ProtocolKind
from ...api.errors import ProtocolError, UnsupportedOperationError
from ...capabilities.types import (
    CommandSemantic,
    DeviceCapabilities,
    TelemetrySemantic,
)
from ..base import ProtocolTransaction, ResponseProgress, SamplePayload
from .framing import (
    CURRENT,
    ENABLE,
    FAULT,
    FINGERS,
    POSITION,
    SPEED,
    TEMPERATURE,
    TORQUE,
    build_request,
    response_data,
    response_route,
)
from .identity import IdentityReader
from .tactile import TactileReader

_VECTOR = Struct(">17h")
_BASELINE = (TelemetrySemantic.ANGLES, TelemetrySemantic.FAULTS)
_READS = {
    TelemetrySemantic.ANGLES: POSITION,
    TelemetrySemantic.MEASURED_SPEEDS: SPEED,
    TelemetrySemantic.CURRENTS: CURRENT,
    TelemetrySemantic.TEMPERATURES: TEMPERATURE,
    TelemetrySemantic.FAULTS: FAULT,
}
_WRITES = {
    CommandSemantic.ANGLES: POSITION,
    CommandSemantic.SPEEDS: SPEED,
    CommandSemantic.TORQUES: TORQUE,
}
_CACHES = {
    CommandSemantic.SPEEDS: TelemetrySemantic.CONFIGURED_SPEEDS,
    CommandSemantic.TORQUES: TelemetrySemantic.CONFIGURED_TORQUES,
}


def _check_profile(capabilities: DeviceCapabilities) -> None:
    if (
        capabilities.model != "L30"
        or capabilities.side is not HandSide.NOT_APPLICABLE
        or capabilities.protocol is not ProtocolKind.L30_Z
    ):
        raise ProtocolError("L30 requires its own side-neutral capabilities")


class L30ZProtocolBackend:
    """One extended CAN FD endpoint; no movement or implicit enable on open."""

    def __init__(self, side: HandSide, *, node_id: int = 1) -> None:
        if side is not HandSide.NOT_APPLICABLE:
            raise ProtocolError("L30 requires NOT_APPLICABLE side")
        self._node = node_id
        self._read_frames = count()
        # On this node each write command has its own ACK ID. Polls and
        # unrelated writes must not exhaust another ID's four-bit counter.
        self._write_frames = {cmd: count() for cmd in (*_WRITES.values(), ENABLE)}
        self._routes = tuple(
            response_route(node_id, command, write=write)
            for write, commands in (
                (False, (*IdentityReader.commands, *_READS.values(), *FINGERS)),
                (True, (*_WRITES.values(), ENABLE)),
            )
            for command in commands
        )

    @property
    def endpoint_id(self) -> tuple[str, int, int]:
        return ("l30", self._node, 0)

    @property
    def route_keys(self) -> tuple[CANRouteKey, ...]:
        return self._routes

    def _exchange(
        self,
        key: Hashable,
        command: int,
        decode: Callable[[bytes, int], ResponseProgress],
        *,
        payload: bytes = b"",
        estimated_duration_s: float = 0.004,
        counter: int | None = None,
    ) -> ProtocolTransaction:
        write = bool(payload)
        if counter is None:
            frames = self._write_frames[command] if write else self._read_frames
            counter = next(frames) & 0x0F
        request = build_request(
            self._node,
            command,
            counter=counter,
            write=write,
            payload=payload,
        )

        def consume(message: object) -> ResponseProgress:
            reply = response_data(message, request, fragmented=command in FINGERS)
            if reply is None:
                return ResponseProgress(matched=False)
            control, body = reply
            return decode(body, control)

        return ProtocolTransaction(
            key=key,
            correlation_key=("l30_z", request.arbitration_id),
            request_messages=(request,),
            response_timeout_s=0.1,
            estimated_duration_s=estimated_duration_s,
            response_consumer=consume,
            response_acknowledges_command=write,
            late_response_guard_s=0.01,
        )

    def identity_transaction(
        self, capabilities: DeviceCapabilities
    ) -> ProtocolTransaction:
        _check_profile(capabilities)
        reader = IdentityReader(capabilities, self._node)

        def stage(command: int) -> ProtocolTransaction:
            return self._exchange(
                ("identity", "l30_z", command),
                command,
                lambda body, _: reader.consume(command, body),
            )

        return _chain(tuple(stage(command) for command in reader.commands))

    def baseline_semantics(
        self, capabilities: DeviceCapabilities
    ) -> tuple[TelemetrySemantic, ...]:
        _check_profile(capabilities)
        return _BASELINE

    def read_transaction(
        self, semantic: TelemetrySemantic, capabilities: DeviceCapabilities
    ) -> ProtocolTransaction:
        _check_profile(capabilities)
        telemetry = capabilities.telemetry_channel(semantic)
        if telemetry is None or not telemetry.device_queried:
            raise UnsupportedOperationError(f"L30 cannot query {semantic.value}")
        if semantic is TelemetrySemantic.FORCE:
            reader = TactileReader(telemetry.channels)
            return _chain(
                tuple(
                    self._exchange(
                        ("read", semantic, command),
                        command,
                        reader.consumer(index),
                        estimated_duration_s=telemetry.estimated_transaction_s
                        / len(FINGERS),
                    )
                    for index, command in enumerate(FINGERS)
                )
            )
        command = _READS[semantic]

        def decode(body: bytes, _: int) -> ResponseProgress:
            byte_vector = command in (TEMPERATURE, FAULT)
            if len(body) != (17 if byte_vector else _VECTOR.size):
                raise ProtocolError(f"invalid L30 {semantic.value} length")
            raw = tuple(body) if byte_vector else _VECTOR.unpack(body)
            sample = SamplePayload(
                semantic=semantic,
                raw=raw,
                fault_statuses=tuple(L30FaultStatus(value) for value in raw)
                if command == FAULT
                else (),
            )._with_checked_range(capabilities)
            return ResponseProgress(matched=True, complete=True, result=sample)

        return self._exchange(
            ("read", semantic),
            command,
            decode,
            estimated_duration_s=telemetry.estimated_transaction_s,
        )

    def command_transaction(
        self,
        semantic: CommandSemantic,
        values: tuple[RawNumber, ...],
        capabilities: DeviceCapabilities,
    ) -> ProtocolTransaction:
        return self._pending_command_transaction(semantic, values, capabilities, None)

    def _pending_command_transaction(
        self,
        semantic: CommandSemantic,
        values: tuple[RawNumber, ...],
        capabilities: DeviceCapabilities,
        previous: ProtocolTransaction | None,
    ) -> ProtocolTransaction:
        _check_profile(capabilities)
        spec = capabilities.command(semantic)
        if spec is None or semantic not in _WRITES:
            raise UnsupportedOperationError(f"L30 cannot set {semantic.value}")
        if len(values) != 17 or any(
            not spec.range_for(index).contains(value)
            for index, value in enumerate(values)
        ):
            raise ProtocolError(f"invalid L30 {semantic.value} vector")
        counter = None
        if previous is not None:
            request = previous.request_messages[0]
            if previous.key != ("command", semantic) or not isinstance(
                request, CANFDMessage
            ):
                raise ProtocolError("cannot replace an unrelated L30 command")
            # Only the counter is shared. The ACK must publish the latest values.
            counter = request.data[1] >> 4
        cached = _CACHES.get(semantic)
        publications = (
            (SamplePayload(cached, raw=values, origin=DataOrigin.COMMAND_CACHE),)
            if cached is not None
            else ()
        )
        return self._exchange(
            ("command", semantic),
            _WRITES[semantic],
            _acknowledgement(publications),
            payload=_VECTOR.pack(*values),
            counter=counter,
        )

    def operation_transaction(
        self, operation: str, capabilities: DeviceCapabilities
    ) -> ProtocolTransaction:
        _check_profile(capabilities)
        if operation not in ("enable", "disable"):
            raise UnsupportedOperationError(f"L30 does not support {operation}")
        disable = self._exchange(
            ("operation", "disable"), ENABLE, _acknowledgement(), payload=bytes(17)
        )
        if operation == "disable":
            return disable
        # Legacy V6 requires an explicit 0 -> 1 edge to re-enable. Use an
        # interruptible runtime delay only after the disable was acknowledged.
        enable = self._exchange(
            ("operation", "enable"), ENABLE, _acknowledgement(), payload=bytes([1]) * 17
        )
        return replace(
            disable, next_transaction=replace(enable, pre_dispatch_delay_s=0.2)
        )

    def decode_report(
        self, message: object, capabilities: DeviceCapabilities
    ) -> tuple[SamplePayload, ...]:
        return ()


def _chain(stages: tuple[ProtocolTransaction, ...]) -> ProtocolTransaction:
    """Allocate rolling counters in wire order; send each stage only after success."""
    current = stages[-1]
    for earlier in reversed(stages[:-1]):
        current = replace(earlier, next_transaction=current)
    return current


def _acknowledgement(
    publications: tuple[SamplePayload, ...] = (),
) -> Callable[[bytes, int], ResponseProgress]:
    def decode(body: bytes, _: int) -> ResponseProgress:
        if body:
            raise ProtocolError("L30 write acknowledgement must contain only status")
        return ResponseProgress(
            matched=True, complete=True, acknowledged=True, publications=publications
        )

    return decode
