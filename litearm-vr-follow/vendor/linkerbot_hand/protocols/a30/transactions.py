"""A30 byte objects with separate actual-state and set-point views."""

from dataclasses import replace

from ...api._readings import RawNumber
from ...api.enums import DataOrigin, HandSide
from ...api.errors import ProtocolError, UnsupportedOperationError, ValidationError
from ...capabilities.types import CommandSemantic, DeviceCapabilities, TelemetrySemantic
from ..base import IdentityResult, ProtocolTransaction, ResponseProgress, SamplePayload
from ..hop.backend import HOPBackend
from ..hop.framing import build_read_message, build_write_message
from ..hop.response import HOPRangeAssembler, serialize_classic_read
from .codec import WIRE_SLOT_COUNT, decode_fault_statuses, wire_slots

_COMMANDS = {
    CommandSemantic.ANGLES: 0x01,
    CommandSemantic.SPEEDS: 0x02,
    CommandSemantic.ACCELERATIONS: 0x03,
    CommandSemantic.CURRENT_LIMITS: 0x04,
    CommandSemantic.VOLTAGE_LIMITS: 0x05,
    CommandSemantic.TORQUES_LIMITS: 0x06,
    CommandSemantic.TEMPERATURE_LIMITS: 0x07,
    CommandSemantic.MOTION_TIMES: 0x08,
    CommandSemantic.STALL_DETECTION_TIMES: 0x09,
    CommandSemantic.STALL_THRESHOLDS: 0x0A,
    CommandSemantic.STALL_HOLD_CURRENTS: 0x0B,
}
_READS = {
    TelemetrySemantic.ANGLES: (0x01, False),
    TelemetrySemantic.CONFIGURED_ANGLES: (0x01, True),
    TelemetrySemantic.MEASURED_SPEEDS: (0x02, False),
    TelemetrySemantic.CONFIGURED_SPEEDS: (0x02, True),
    TelemetrySemantic.CONFIGURED_ACCELERATIONS: (0x03, True),
    TelemetrySemantic.CURRENTS: (0x04, False),
    TelemetrySemantic.CURRENT_LIMITS: (0x04, True),
    TelemetrySemantic.VOLTAGES: (0x05, False),
    TelemetrySemantic.VOLTAGE_LIMITS: (0x05, True),
    TelemetrySemantic.TORQUES: (0x06, False),
    TelemetrySemantic.TORQUES_LIMITS: (0x06, True),
    TelemetrySemantic.TEMPERATURES: (0x07, False),
    TelemetrySemantic.TEMPERATURE_LIMITS: (0x07, True),
    TelemetrySemantic.MOTION_TIMES: (0x08, True),
    TelemetrySemantic.STALL_DETECTION_TIMES: (0x09, True),
    TelemetrySemantic.STALL_THRESHOLDS: (0x0A, True),
    TelemetrySemantic.STALL_HOLD_CURRENTS: (0x0B, True),
    TelemetrySemantic.FAULTS: (0x0C, False),
}


class A30ProtocolBackend(HOPBackend):
    """Use documented 36-slot objects, never the deployed O30 compact layout."""

    def __init__(
        self,
        side: HandSide,
        *,
        request_id: int | None = None,
        brs: bool = False,
        can_fd: bool = True,
    ) -> None:
        if request_id is None:
            raise ValidationError("A30 preview requires an explicit hop_request_id")
        super().__init__(side, request_id=request_id, brs=brs, can_fd=can_fd)
        self._mapping_verified = False

    def identity_transaction(
        self, capabilities: DeviceCapabilities
    ) -> ProtocolTransaction:
        # Mapping is mutable device configuration. Verify it on every identity
        # read and connection; unsupported remapping must never move wrong joints.
        if not capabilities.identity.verified:
            self._mapping_verified = False
        return self._append_mapping_check(super().identity_transaction(capabilities))

    def _observe_identity(self, identity: IdentityResult) -> None:
        # A different device or firmware cannot inherit the previous mapping check.
        if identity.fingerprint != self._identity_fingerprint:
            self._mapping_verified = False
        super()._observe_identity(identity)

    def _append_mapping_check(
        self, transaction: ProtocolTransaction
    ) -> ProtocolTransaction:
        def next_stage() -> ProtocolTransaction:
            following = transaction.build_next_transaction()
            return (
                self._mapping_transaction()
                if following is None
                else self._append_mapping_check(following)
            )

        return replace(
            transaction, next_transaction=None, next_transaction_factory=next_stage
        )

    def _mapping_transaction(self) -> ProtocolTransaction:
        assembler = HOPRangeAssembler(
            0,
            sub_index=0x25,
            length=1,
            rts=True,
            response_id=self._addressing.response_id,
        )

        def consume(message: object) -> ResponseProgress:
            matched, complete = assembler.consume(message)
            if complete is None:
                return ResponseProgress(matched=matched)
            if complete != b"\x00":
                self._mapping_verified = False
                raise UnsupportedOperationError(
                    "A30 preview requires joint mapping disabled (MI 0x00/SI 0x25)"
                )
            self._mapping_verified = True
            return ResponseProgress(matched=True, complete=True)

        return ProtocolTransaction(
            key=("identity", "A30", "mapping"),
            correlation_key=("hop", self._addressing.response_id),
            request_messages=(
                build_read_message(
                    0,
                    sub_index=0x25,
                    length=1,
                    rts=True,
                    request_id=self._addressing.request_id,
                    brs=self._addressing.brs,
                    can_fd=self._addressing.can_fd,
                ),
            ),
            response_timeout_s=0.1,
            estimated_duration_s=0.003,
            response_consumer=consume,
            late_response_guard_s=0.01,
        )

    def read_transaction(
        self,
        semantic: TelemetrySemantic,
        capabilities: DeviceCapabilities,
    ) -> ProtocolTransaction:
        if semantic is TelemetrySemantic.FORCE:
            return self.sensor_transaction(capabilities)
        channel = capabilities.telemetry_channel(semantic)
        if channel is None or not channel.device_queried or semantic not in _READS:
            raise UnsupportedOperationError(f"A30 has no query for {semantic.value}")
        self._require_physical_mapping()
        mi, rts = _READS[semantic]
        slots = wire_slots(channel.channels)
        assembler = HOPRangeAssembler(
            mi,
            sub_index=0,
            length=WIRE_SLOT_COUNT,
            rts=rts,
            response_id=self._addressing.response_id,
        )

        def consume(message: object) -> ResponseProgress:
            matched, complete = assembler.consume(message)
            if complete is None:
                return ResponseProgress(matched=matched)
            raw = tuple(complete[index] for index in slots)
            return ResponseProgress(
                matched=True,
                complete=True,
                result=SamplePayload(
                    semantic=semantic,
                    raw=raw,
                    origin=DataOrigin.DEVICE_CONFIG_RESPONSE
                    if rts
                    else DataOrigin.DEVICE_RESPONSE,
                    fault_statuses=decode_fault_statuses(raw)
                    if semantic is TelemetrySemantic.FAULTS
                    else (),
                )._with_checked_range(capabilities),
            )

        transaction = ProtocolTransaction(
            key=("read", semantic),
            correlation_key=("hop", self._addressing.response_id),
            request_messages=(
                build_read_message(
                    mi,
                    sub_index=0,
                    length=WIRE_SLOT_COUNT,
                    rts=rts,
                    request_id=self._addressing.request_id,
                    brs=self._addressing.brs,
                    can_fd=self._addressing.can_fd,
                ),
            ),
            response_timeout_s=0.1,
            estimated_duration_s=channel.estimated_transaction_s,
            response_consumer=consume,
            late_response_guard_s=0.01,
        )
        return serialize_classic_read(transaction, self._addressing)

    def command_transaction(
        self,
        semantic: CommandSemantic,
        values: tuple[RawNumber, ...],
        capabilities: DeviceCapabilities,
    ) -> ProtocolTransaction:
        channel = capabilities.command(semantic)
        if channel is None or semantic not in _COMMANDS:
            raise UnsupportedOperationError(f"A30 has no command for {semantic.value}")
        self._require_physical_mapping()
        if len(values) != len(channel.channels) or any(
            type(value) is not int or not channel.range_for(index).contains(value)
            for index, value in enumerate(values)
        ):
            raise ProtocolError(
                "A30 vector requires one unsigned byte per installed joint"
            )
        slots = wire_slots(channel.channels)
        payload = bytearray(WIRE_SLOT_COUNT)
        for slot, value in zip(slots, values):
            payload[slot] = int(value)
        feedback = bytearray(WIRE_SLOT_COUNT)
        mi = _COMMANDS[semantic]
        rts = semantic is not CommandSemantic.ANGLES
        fragment_size = WIRE_SLOT_COUNT if self._addressing.can_fd else 5

        def stage(start: int) -> ProtocolTransaction:
            end = min(start + fragment_size, WIRE_SLOT_COUNT)
            final = end == WIRE_SLOT_COUNT
            assembler = HOPRangeAssembler(
                mi,
                sub_index=start,
                length=end - start,
                rts=rts,
                response_id=self._addressing.response_id,
            )

            def consume(message: object) -> ResponseProgress:
                matched, complete = assembler.consume(message)
                if complete is None:
                    return ResponseProgress(matched=matched)
                feedback[start:end] = complete
                sample = None
                if final and semantic is CommandSemantic.ANGLES:
                    sample = SamplePayload(
                        semantic=TelemetrySemantic.ANGLES,
                        raw=tuple(feedback[index] for index in slots),
                        origin=DataOrigin.DEVICE_COMMAND_FEEDBACK,
                    )._with_checked_range(capabilities)
                return ResponseProgress(
                    matched=True, complete=True, acknowledged=True, result=sample
                )

            return ProtocolTransaction(
                key=("command", semantic),
                correlation_key=("hop", self._addressing.response_id),
                request_messages=(
                    build_write_message(
                        mi,
                        sub_index=start,
                        payload=bytes(payload[start:end]),
                        rts=rts,
                        request_id=self._addressing.request_id,
                        brs=self._addressing.brs,
                        can_fd=self._addressing.can_fd,
                    ),
                ),
                response_timeout_s=0.1,
                estimated_duration_s=0.003,
                response_consumer=consume,
                response_acknowledges_command=True,
                late_response_guard_s=0.01,
                next_transaction_factory=None if final else lambda: stage(end),
            )

        return stage(0)

    def operation_transaction(
        self, operation: str, capabilities: DeviceCapabilities
    ) -> ProtocolTransaction:
        raise UnsupportedOperationError(f"A30 preview does not declare {operation}")

    def _require_physical_mapping(self) -> None:
        if not self._mapping_verified:
            raise UnsupportedOperationError(
                "A30 joint mapping has not been verified as disabled; "
                "retry get_device_info() or reopen the device"
            )
