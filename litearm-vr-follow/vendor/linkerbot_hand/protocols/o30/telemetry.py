"""O30 actual-state and set-point V25 read transactions."""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass

from ...api._readings import JointFaultStatus
from ...api.enums import DataOrigin
from ...api.errors import UnsupportedOperationError
from ...capabilities.types import DeviceCapabilities, TelemetrySemantic
from ..base import ProtocolTransaction, ResponseProgress, SamplePayload
from ..hop.response import serialize_classic_read
from .codec import (
    MI_CURRENT,
    MI_FAULT,
    MI_POSITION,
    MI_SPEED,
    MI_STALL_HOLD_CURRENT,
    MI_STALL_TIME,
    MI_TEMPERATURE,
    WIRE_SLOT_COUNT,
    decode_fault_statuses,
    decode_v25,
)
from .framing import HOPAddressing, build_read_message
from .response import HOPRangeAssembler


@dataclass(frozen=True, slots=True)
class _ReadObject:
    main_index: int
    rts: bool = False
    origin: DataOrigin = DataOrigin.DEVICE_RESPONSE
    # Optional protocol-specific decoder that turns the raw vector into typed
    # per-joint status values published alongside it. Declared here rather than
    # branched on inside ``consume`` so the read table stays the single place
    # that describes each object.
    decode_statuses: (
        Callable[[tuple[int, ...]], tuple[JointFaultStatus, ...]] | None
    ) = None


_READ_OBJECTS = {
    TelemetrySemantic.ANGLES: _ReadObject(MI_POSITION),
    TelemetrySemantic.MEASURED_SPEEDS: _ReadObject(MI_SPEED),
    TelemetrySemantic.CONFIGURED_SPEEDS: _ReadObject(
        MI_SPEED,
        rts=True,
        origin=DataOrigin.DEVICE_CONFIG_RESPONSE,
    ),
    TelemetrySemantic.CURRENTS: _ReadObject(MI_CURRENT),
    TelemetrySemantic.CURRENT_LIMITS: _ReadObject(
        MI_CURRENT,
        rts=True,
        origin=DataOrigin.DEVICE_CONFIG_RESPONSE,
    ),
    TelemetrySemantic.TEMPERATURES: _ReadObject(MI_TEMPERATURE),
    TelemetrySemantic.FAULTS: _ReadObject(
        MI_FAULT,
        # Bit meanings come from the 0.0.4 protocol frame table and have not been
        # confirmed against a real fault on hardware: reproducing them needs the
        # device to actually stall, overheat, or drop an actuator. ``raw`` is
        # always preserved untouched so a caller can re-check the bits.
        decode_statuses=decode_fault_statuses,
    ),
    TelemetrySemantic.STALL_DETECTION_TIMES: _ReadObject(
        MI_STALL_TIME,
        rts=True,
        origin=DataOrigin.DEVICE_CONFIG_RESPONSE,
    ),
    TelemetrySemantic.STALL_HOLD_CURRENTS: _ReadObject(
        MI_STALL_HOLD_CURRENT,
        rts=True,
        origin=DataOrigin.DEVICE_CONFIG_RESPONSE,
    ),
}


def read_transaction(
    semantic: TelemetrySemantic,
    capabilities: DeviceCapabilities,
    addressing: HOPAddressing,
) -> ProtocolTransaction:
    """Build one compact 25-slot query returning twenty installed channels."""

    telemetry = capabilities.telemetry_channel(semantic)
    if telemetry is None or not telemetry.device_queried:
        raise UnsupportedOperationError(f"O30 has no active query for {semantic.value}")
    try:
        profile = _READ_OBJECTS[semantic]
    except KeyError as error:
        raise UnsupportedOperationError(
            f"O30 has no protocol read for {semantic.value}"
        ) from error
    assembler = HOPRangeAssembler(
        profile.main_index,
        sub_index=0,
        length=WIRE_SLOT_COUNT,
        rts=profile.rts,
        response_id=addressing.response_id,
    )

    def consume(message: object) -> ResponseProgress:
        matched, complete = assembler.consume(message)
        if complete is None:
            return ResponseProgress(matched=matched)
        raw = decode_v25(complete)
        return ResponseProgress(
            matched=True,
            complete=True,
            result=SamplePayload(
                semantic=semantic,
                raw=raw,
                origin=profile.origin,
                fault_statuses=(
                    ()
                    if profile.decode_statuses is None
                    else profile.decode_statuses(raw)
                ),
            )._with_checked_range(capabilities),
        )

    transaction = ProtocolTransaction(
        key=("read", semantic),
        correlation_key=("hop", addressing.response_id),
        request_messages=(
            build_read_message(
                profile.main_index,
                sub_index=0,
                length=WIRE_SLOT_COUNT,
                rts=profile.rts,
                request_id=addressing.request_id,
                brs=addressing.brs,
                can_fd=addressing.can_fd,
            ),
        ),
        response_timeout_s=0.1,
        estimated_duration_s=telemetry.estimated_transaction_s,
        response_consumer=consume,
        late_response_guard_s=0.01,
    )
    return serialize_classic_read(transaction, addressing)


__all__ = ["read_transaction"]
