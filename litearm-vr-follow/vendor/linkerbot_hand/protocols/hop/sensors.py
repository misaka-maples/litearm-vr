"""Descriptor-driven HOP HOP 0.0.4 tactile sensor transactions."""

from __future__ import annotations

import math
import struct
from collections.abc import Callable
from dataclasses import replace

from ...api._readings import (
    TactileFieldDescriptor,
    TactileFieldSample,
    TactileSensorMetadata,
    TactileSensorSample,
)
from ...api.enums import DataOrigin
from ...api.errors import (
    ProtocolError,
    UnsupportedFirmwareError,
    UnsupportedOperationError,
)
from ...capabilities.types import DeviceCapabilities, TelemetrySemantic
from ..base import (
    ProtocolTransaction,
    ResponseProgress,
    SamplePayload,
    SensorInfoResult,
)
from .framing import (
    MAX_FRAGMENT_LENGTH,
    HOPAddressing,
    build_read_message,
    build_write_message,
    matching_response_frame,
)
from .objects import (
    MI_SENSOR_DATA_1,
    MI_SENSOR_DATA_2,
    MI_SENSOR_DATA_3,
    MI_SENSOR_INFO,
)
from .response import HOPRangeAssembler, serialize_classic_read

SENSOR_NAMES = ("thumb", "index", "middle", "ring", "pinky")

_SI_SENSOR_TYPE = 0x00
_SI_DATA_UNIT = 0x20
_SI_DATA_RANGE = 0x28
_SI_MAXIMUM_ROWS = 0x29
_SI_MAXIMUM_COLUMNS = 0x2A
_SI_DESCRIPTOR_LENGTH = 0x2B
_SI_DESCRIPTOR = 0x2C
_SI_TOTAL_DATA_LENGTH = 0x6C
_SI_SELECTED_SENSOR = 0x6E
_SI_REQUESTED_ROWS = 0x6F
_SI_REQUESTED_COLUMNS = 0x70
_SI_VALID_DATA_POSITION_MODE = 0x71
_SI_RECTANGLE_FILL = 0x72

_METADATA_PREFIX_LENGTH = _SI_DESCRIPTOR - _SI_SENSOR_TYPE
_MAX_DESCRIPTOR_LENGTH = _SI_TOTAL_DATA_LENGTH - _SI_DESCRIPTOR
_SENSOR_CONTROL_LENGTH = 5
_MAX_SENSOR_DATA_LENGTH = 765
_CLASSIC_STAGE_ESTIMATE_S = 0.003
# SocketCAN measurements on O30 0062, BRS off: selector ACK 1.82 ms,
# two-fragment read 2.75 ms. These scheduling hints do not set RX timeouts.
_FD_SINGLE_FRAGMENT_ESTIMATE_S = 0.0018
_FD_ADDITIONAL_FRAGMENT_ESTIMATE_S = 0.0009
_RESPONSE_TIMEOUT_S = 0.1
_LATE_RESPONSE_GUARD_S = 0.01

_SEMANTICS = frozenset(
    {
        "Fn",
        "Ft",
        "Fd",
        "Px",
        "FnS",
        "FtS",
        "FdS",
        "Rsv",
        "x",
        "y",
        "z",
        "xyz",
        "xS",
        "yS",
        "zS",
        "T",
    }
)
_DATA_TYPES = {
    "U8": ("B", 1),
    "I8": ("b", 1),
    "U16": ("H", 2),
    "I16": ("h", 2),
    "U32": ("I", 4),
    "I32": ("i", 4),
    "F32": ("f", 4),
}

_NextFactory = Callable[[], ProtocolTransaction | None]


def parse_tactile_descriptor(
    descriptor_text: str,
    *,
    total_data_length: int | None = None,
) -> tuple[TactileFieldDescriptor, ...]:
    """Parse one 0.0.4 descriptor and calculate every byte range."""

    if not isinstance(descriptor_text, str) or not descriptor_text:
        raise ProtocolError("HOP tactile descriptor must be a non-empty string")
    if total_data_length is not None and (
        type(total_data_length) is not int or total_data_length < 0
    ):
        raise ProtocolError("HOP tactile total data length must be non-negative")

    fields: list[TactileFieldDescriptor] = []
    byte_offset = 0
    for item in descriptor_text.split(";"):
        parts = item.split("_")
        if len(parts) != 3:
            raise ProtocolError(f"HOP tactile descriptor field {item!r} is malformed")
        semantic, data_type, count_text = parts
        semantic = {"FNS": "FnS", "FTS": "FtS", "FDS": "FdS"}.get(semantic, semantic)
        if semantic not in _SEMANTICS:
            raise ProtocolError(
                f"HOP tactile descriptor semantic {semantic!r} is unsupported"
            )
        try:
            _format, scalar_size = _DATA_TYPES[data_type]
        except KeyError as error:
            raise ProtocolError(
                f"HOP tactile descriptor data type {data_type!r} is unsupported"
            ) from error
        if (
            not count_text.isascii()
            or not count_text.isdecimal()
            or count_text.startswith("0")
        ):
            raise ProtocolError(
                f"HOP tactile descriptor count {count_text!r} is invalid"
            )
        element_count = int(count_text)
        scalar_count = element_count * (3 if semantic == "xyz" else 1)
        byte_length = scalar_count * scalar_size
        fields.append(
            TactileFieldDescriptor(
                semantic=semantic,
                data_type=data_type,
                element_count=element_count,
                byte_offset=byte_offset,
                byte_length=byte_length,
            )
        )
        byte_offset += byte_length

    if total_data_length is not None and byte_offset != total_data_length:
        raise ProtocolError(
            "HOP tactile descriptor defines "
            f"{byte_offset} bytes but device reports {total_data_length}"
        )
    return tuple(fields)


def decode_tactile_fields(
    descriptors: tuple[TactileFieldDescriptor, ...],
    raw_data: bytes,
) -> tuple[TactileFieldSample, ...]:
    """Decode exact little-endian values while preserving the source bytes."""

    if not isinstance(descriptors, tuple) or not descriptors:
        raise ProtocolError("HOP tactile field descriptors are empty")
    if any(not isinstance(value, TactileFieldDescriptor) for value in descriptors):
        raise ProtocolError("HOP tactile descriptors contain an invalid field")
    if not isinstance(raw_data, bytes):
        raise ProtocolError("HOP tactile data must be bytes")
    expected_length = sum(value.byte_length for value in descriptors)
    if len(raw_data) != expected_length:
        raise ProtocolError(
            f"HOP tactile data contains {len(raw_data)} bytes; "
            f"descriptor requires {expected_length}"
        )

    samples: list[TactileFieldSample] = []
    for descriptor in descriptors:
        format_code, _scalar_size = _DATA_TYPES[descriptor.data_type]
        scalar_count = descriptor.element_count * (
            3 if descriptor.semantic == "xyz" else 1
        )
        values = struct.unpack_from(
            f"<{scalar_count}{format_code}",
            raw_data,
            descriptor.byte_offset,
        )
        if descriptor.data_type == "F32" and any(
            not math.isfinite(value) for value in values
        ):
            raise ProtocolError("HOP tactile F32 data must contain finite values")
        decoded_values = (
            tuple(
                (values[index], values[index + 1], values[index + 2])
                for index in range(0, len(values), 3)
            )
            if descriptor.semantic == "xyz"
            else values
        )
        samples.append(
            TactileFieldSample(
                descriptor=descriptor,
                values=decoded_values,
            )
        )
    return tuple(samples)


def sensor_data_chunks(
    total_data_length: int, *, max_request_length: int = MAX_FRAGMENT_LENGTH
) -> tuple[tuple[int, int, int], ...]:
    """Split read requests at 255-byte object pages, not response boundaries.

    Keep the legacy 61-byte requests by default. A verified FD sensor can use
    a larger request; its response still arrives in at most 61-byte fragments.
    """

    if type(total_data_length) is not int or not (
        1 <= total_data_length <= _MAX_SENSOR_DATA_LENGTH
    ):
        raise ProtocolError(
            f"HOP tactile data length must be in 1..{_MAX_SENSOR_DATA_LENGTH}"
        )
    if type(max_request_length) is not int or not 1 <= max_request_length <= 255:
        raise ProtocolError("HOP sensor request length must be within 1..255")
    chunks: list[tuple[int, int, int]] = []
    global_offset = 0
    while global_offset < total_data_length:
        if global_offset < 255:
            main_index, channel_start, channel_end = MI_SENSOR_DATA_1, 0, 255
        elif global_offset < 510:
            main_index, channel_start, channel_end = MI_SENSOR_DATA_2, 255, 510
        else:
            main_index, channel_start, channel_end = MI_SENSOR_DATA_3, 510, 765
        length = min(
            max_request_length,
            total_data_length - global_offset,
            channel_end - global_offset,
        )
        chunks.append((main_index, global_offset - channel_start, length))
        global_offset += length
    return tuple(chunks)


def sensor_info_transaction(
    capabilities: DeviceCapabilities,
    addressing: HOPAddressing,
    *,
    metadata_cache: dict[int, TactileSensorMetadata],
) -> ProtocolTransaction | SensorInfoResult:
    """Read only 0x31 metadata; force acquisition reuses this exact cache."""
    if set(metadata_cache) == set(range(1, len(SENSOR_NAMES) + 1)):
        return SensorInfoResult(tuple(metadata_cache.values()))
    return tactile_transaction(
        capabilities, addressing, metadata_cache=metadata_cache, metadata_only=True
    )


def tactile_transaction(
    capabilities: DeviceCapabilities,
    addressing: HOPAddressing,
    *,
    metadata_cache: dict[int, TactileSensorMetadata],
    batch_reads: bool = False,
    metadata_only: bool = False,
) -> ProtocolTransaction:
    """Read all five HOP fingertip sensors as one atomic force sample."""

    telemetry = capabilities.telemetry_channel(TelemetrySemantic.FORCE)
    if telemetry is None or not telemetry.device_queried:
        raise UnsupportedOperationError("HOP has no active tactile query")
    if set(metadata_cache) == set(range(1, len(SENSOR_NAMES) + 1)):
        return replace(
            _data_transaction(
                metadata_cache, addressing=addressing, batch_reads=batch_reads
            ),
            firmware_optional=True,
        )

    if not addressing.can_fd:
        # Some deployed O30 firmware reports NO_SENSOR but does not implement
        # the selector ACK. A single absent finger must not suppress the others.
        no_sensor = False

        def check_sensor_type(data: bytes) -> None:
            nonlocal no_sensor
            no_sensor = data.split(b"\x00", 1)[0].strip() == b"NO_SENSOR"

        def select_metadata() -> ProtocolTransaction:
            transaction = _metadata_select_transaction(
                1,
                {},
                addressing=addressing,
                metadata_cache=metadata_cache,
                batch_reads=batch_reads,
                metadata_only=metadata_only,
            )
            if not no_sensor or capabilities.identity.firmware != "1.0.0":
                return transaction
            type_reply = HOPRangeAssembler(
                MI_SENSOR_INFO,
                sub_index=_SI_SENSOR_TYPE,
                length=32,
                rts=False,
                response_id=addressing.response_id,
            )

            def consume(message: object) -> ResponseProgress:
                frame = matching_response_frame(message, addressing.response_id)
                if frame is not None and frame.main_index == MI_SENSOR_INFO:
                    # Captured O30 1.0.0 repeats the complete NO_SENSOR type
                    # instead of selector ACK. Faults and other object replies
                    # cannot establish absence and go through normal matching.
                    matched, complete = type_reply.consume(message)
                    if complete is not None:
                        if complete.split(b"\x00", 1)[0].strip() == b"NO_SENSOR":
                            raise UnsupportedFirmwareError(
                                "O30 repeats NO_SENSOR instead of tactile selector ACK"
                            )
                        raise ProtocolError("unexpected sensor type during selection")
                    if matched:
                        return ResponseProgress(matched=True)
                return transaction.consume(message)

            return replace(transaction, response_consumer=consume)

        return replace(
            _read_stage(
                key=("read", TelemetrySemantic.FORCE, "sensor_presence"),
                main_index=MI_SENSOR_INFO,
                sub_index=_SI_SENSOR_TYPE,
                length=32,
                on_data=check_sensor_type,
                addressing=addressing,
                next_factory=select_metadata,
            ),
            firmware_optional=True,
        )

    metadata: dict[int, TactileSensorMetadata] = {}
    first = _metadata_select_transaction(
        1,
        metadata,
        addressing=addressing,
        metadata_cache=metadata_cache,
        batch_reads=batch_reads,
        metadata_only=metadata_only,
    )
    return replace(first, firmware_optional=True)


def _metadata_select_transaction(
    selected_sensor: int,
    metadata: dict[int, TactileSensorMetadata],
    *,
    addressing: HOPAddressing,
    metadata_cache: dict[int, TactileSensorMetadata],
    batch_reads: bool = False,
    metadata_only: bool = False,
) -> ProtocolTransaction:
    payload = bytes((selected_sensor,))

    def next_stage() -> ProtocolTransaction:
        return _metadata_prefix_transaction(
            selected_sensor,
            metadata,
            addressing=addressing,
            metadata_cache=metadata_cache,
            batch_reads=batch_reads,
            metadata_only=metadata_only,
        )

    return _write_stage(
        key=("read", TelemetrySemantic.FORCE, "select_metadata", selected_sensor),
        sub_index=_SI_SELECTED_SENSOR,
        payload=payload,
        addressing=addressing,
        next_factory=next_stage,
    )


def _metadata_prefix_transaction(
    selected_sensor: int,
    metadata: dict[int, TactileSensorMetadata],
    *,
    addressing: HOPAddressing,
    metadata_cache: dict[int, TactileSensorMetadata],
    batch_reads: bool = False,
    metadata_only: bool = False,
) -> ProtocolTransaction:
    values: dict[str, bytes] = {}

    def consume_prefix(data: bytes) -> None:
        values["prefix"] = data
        descriptor_length = data[_SI_DESCRIPTOR_LENGTH]
        if descriptor_length > _MAX_DESCRIPTOR_LENGTH:
            raise ProtocolError(
                f"HOP tactile descriptor length {descriptor_length} exceeds 64"
            )

    def next_stage() -> ProtocolTransaction:
        descriptor_length = values["prefix"][_SI_DESCRIPTOR_LENGTH]
        if descriptor_length == 0:
            values["descriptor"] = b""
            return _metadata_total_length_transaction(
                selected_sensor,
                metadata,
                values,
                addressing=addressing,
                metadata_cache=metadata_cache,
                batch_reads=batch_reads,
                metadata_only=metadata_only,
            )
        return _metadata_descriptor_transaction(
            selected_sensor,
            metadata,
            values,
            descriptor_length=descriptor_length,
            addressing=addressing,
            metadata_cache=metadata_cache,
            batch_reads=batch_reads,
            metadata_only=metadata_only,
        )

    return _read_stage(
        key=("read", TelemetrySemantic.FORCE, "metadata_prefix", selected_sensor),
        main_index=MI_SENSOR_INFO,
        sub_index=_SI_SENSOR_TYPE,
        length=_METADATA_PREFIX_LENGTH,
        on_data=consume_prefix,
        addressing=addressing,
        next_factory=next_stage,
    )


def _metadata_descriptor_transaction(
    selected_sensor: int,
    metadata: dict[int, TactileSensorMetadata],
    values: dict[str, bytes],
    *,
    descriptor_length: int,
    addressing: HOPAddressing,
    metadata_cache: dict[int, TactileSensorMetadata],
    batch_reads: bool = False,
    metadata_only: bool = False,
) -> ProtocolTransaction:
    def consume_descriptor(data: bytes) -> None:
        values["descriptor"] = data

    def next_stage() -> ProtocolTransaction:
        return _metadata_total_length_transaction(
            selected_sensor,
            metadata,
            values,
            addressing=addressing,
            metadata_cache=metadata_cache,
            batch_reads=batch_reads,
            metadata_only=metadata_only,
        )

    return _read_stage(
        key=("read", TelemetrySemantic.FORCE, "descriptor", selected_sensor),
        main_index=MI_SENSOR_INFO,
        sub_index=_SI_DESCRIPTOR,
        length=descriptor_length,
        on_data=consume_descriptor,
        addressing=addressing,
        next_factory=next_stage,
    )


def _metadata_total_length_transaction(
    selected_sensor: int,
    metadata: dict[int, TactileSensorMetadata],
    values: dict[str, bytes],
    *,
    addressing: HOPAddressing,
    metadata_cache: dict[int, TactileSensorMetadata],
    batch_reads: bool = False,
    metadata_only: bool = False,
) -> ProtocolTransaction:
    def consume_total_length(data: bytes) -> None:
        values["total_data_length"] = data

    def next_stage() -> ProtocolTransaction:
        return _metadata_controls_transaction(
            selected_sensor,
            metadata,
            values,
            addressing=addressing,
            metadata_cache=metadata_cache,
            batch_reads=batch_reads,
            metadata_only=metadata_only,
        )

    return _read_stage(
        key=("read", TelemetrySemantic.FORCE, "total_length", selected_sensor),
        main_index=MI_SENSOR_INFO,
        sub_index=_SI_TOTAL_DATA_LENGTH,
        length=2,
        on_data=consume_total_length,
        addressing=addressing,
        next_factory=next_stage,
    )


def _metadata_controls_transaction(
    selected_sensor: int,
    metadata: dict[int, TactileSensorMetadata],
    values: dict[str, bytes],
    *,
    addressing: HOPAddressing,
    metadata_cache: dict[int, TactileSensorMetadata],
    batch_reads: bool = False,
    metadata_only: bool = False,
) -> ProtocolTransaction:
    final_sensor = selected_sensor == len(SENSOR_NAMES)

    def consume_controls(data: bytes) -> SensorInfoResult | None:
        parsed = _build_metadata(selected_sensor, values, data)
        metadata[selected_sensor] = parsed
        if final_sensor:
            metadata_cache.clear()
            metadata_cache.update(metadata)
            if metadata_only:
                return SensorInfoResult(tuple(metadata.values()))
        return None

    def next_stage() -> ProtocolTransaction:
        if not final_sensor:
            return _metadata_select_transaction(
                selected_sensor + 1,
                metadata,
                addressing=addressing,
                metadata_cache=metadata_cache,
                batch_reads=batch_reads,
                metadata_only=metadata_only,
            )
        return _data_transaction(
            metadata, addressing=addressing, batch_reads=batch_reads
        )

    return _read_stage(
        key=("read", TelemetrySemantic.FORCE, "controls", selected_sensor),
        main_index=MI_SENSOR_INFO,
        sub_index=_SI_SELECTED_SENSOR,
        length=_SENSOR_CONTROL_LENGTH,
        on_data=consume_controls,
        addressing=addressing,
        next_factory=None if metadata_only and final_sensor else next_stage,
    )


def _build_metadata(
    selected_sensor: int,
    values: dict[str, bytes],
    controls: bytes,
) -> TactileSensorMetadata:
    prefix = values["prefix"]
    sensor_type = _decode_padded_text(prefix[:_SI_DATA_UNIT], "sensor type")
    if sensor_type is None:
        raise ProtocolError("HOP tactile sensor type is empty")
    data_unit = _decode_padded_text(
        prefix[_SI_DATA_UNIT:_SI_DATA_RANGE],
        "data unit",
    )
    descriptor_data = values["descriptor"]
    descriptor_text = _decode_descriptor(descriptor_data)
    total_data_length = int.from_bytes(values["total_data_length"], "little")
    if controls[0] != selected_sensor:
        raise ProtocolError(
            f"HOP selected sensor changed from {selected_sensor} to {controls[0]}"
        )
    valid_data_position_mode = _decode_switch(
        controls[_SI_VALID_DATA_POSITION_MODE - _SI_SELECTED_SENSOR],
        "valid data position mode",
    )
    rectangle_fill = _decode_switch(
        controls[_SI_RECTANGLE_FILL - _SI_SELECTED_SENSOR],
        "rectangle fill",
    )

    if descriptor_text is None:
        if total_data_length != 0:
            raise ProtocolError("HOP tactile sensor reports data without a descriptor")
        if sensor_type != "NO_SENSOR":
            raise ProtocolError("HOP installed tactile sensor has no descriptor")
        descriptors: tuple[TactileFieldDescriptor, ...] = ()
    else:
        if sensor_type == "NO_SENSOR":
            raise ProtocolError("HOP NO_SENSOR metadata contains a descriptor")
        descriptors = parse_tactile_descriptor(
            descriptor_text,
            total_data_length=total_data_length,
        )
        if total_data_length > _MAX_SENSOR_DATA_LENGTH:
            raise ProtocolError("HOP tactile data exceeds three 255-byte pages")
    return TactileSensorMetadata(
        selected_sensor=selected_sensor,
        sensor_name=SENSOR_NAMES[selected_sensor - 1],
        sensor_type=sensor_type,
        data_unit=data_unit,
        data_range=prefix[_SI_DATA_RANGE],
        maximum_rows=prefix[_SI_MAXIMUM_ROWS],
        maximum_columns=prefix[_SI_MAXIMUM_COLUMNS],
        requested_rows=controls[_SI_REQUESTED_ROWS - _SI_SELECTED_SENSOR],
        requested_columns=controls[_SI_REQUESTED_COLUMNS - _SI_SELECTED_SENSOR],
        valid_data_position_mode=valid_data_position_mode,
        rectangle_fill=rectangle_fill,
        descriptor_text=descriptor_text,
        field_descriptors=descriptors,
        total_data_length=total_data_length,
    )


def _data_transaction(
    metadata: dict[int, TactileSensorMetadata],
    *,
    addressing: HOPAddressing,
    batch_reads: bool = False,
) -> ProtocolTransaction:
    available = tuple(
        selected_sensor
        for selected_sensor in range(1, len(SENSOR_NAMES) + 1)
        if metadata[selected_sensor].available
    )
    if not available:
        raise UnsupportedFirmwareError("HOP reports no available fingertip sensors")
    # Keep five stable identities. An absent sensor has no bytes or fields;
    # it is distinct from a present sensor that measured zero force.
    samples = {
        index: TactileSensorSample(metadata=value, raw_data=b"", fields=())
        for index, value in metadata.items()
        if not value.available
    }
    return _data_select_transaction(
        available,
        0,
        metadata,
        samples,
        addressing=addressing,
        batch_reads=batch_reads,
    )


def _data_select_transaction(
    available: tuple[int, ...],
    sensor_position: int,
    metadata: dict[int, TactileSensorMetadata],
    samples: dict[int, TactileSensorSample],
    *,
    addressing: HOPAddressing,
    batch_reads: bool = False,
) -> ProtocolTransaction:
    selected_sensor = available[sensor_position]
    payload = bytes((selected_sensor,))
    sensor = metadata[selected_sensor]
    # A CAN FD *response fragment* carries at most 61 object bytes. A read
    # request may cover a larger range, assembled by HOPRangeAssembler. Limit
    # batching to the supported YuanChu/HWK layouts; keep other sensor
    # types and classic CAN on their existing request sequence.
    request_limit = (
        255
        if (
            batch_reads
            and addressing.can_fd
            and (sensor.sensor_type, sensor.total_data_length)
            in {("TSSP_YC", 241), ("TSSP_HWK", 78), ("HUAWEIKE", 74)}
        )
        else MAX_FRAGMENT_LENGTH
    )

    def next_stage() -> ProtocolTransaction:
        return _data_chunk_transaction(
            available,
            sensor_position,
            metadata,
            samples,
            chunks=sensor_data_chunks(
                sensor.total_data_length, max_request_length=request_limit
            ),
            chunk_position=0,
            raw_data=bytearray(metadata[selected_sensor].total_data_length),
            global_offset=0,
            addressing=addressing,
            batch_reads=batch_reads,
        )

    return _write_stage(
        key=("read", TelemetrySemantic.FORCE, "select_data", selected_sensor),
        sub_index=_SI_SELECTED_SENSOR,
        payload=payload,
        addressing=addressing,
        next_factory=next_stage,
    )


def _data_chunk_transaction(
    available: tuple[int, ...],
    sensor_position: int,
    metadata: dict[int, TactileSensorMetadata],
    samples: dict[int, TactileSensorSample],
    *,
    chunks: tuple[tuple[int, int, int], ...],
    chunk_position: int,
    raw_data: bytearray,
    global_offset: int,
    addressing: HOPAddressing,
    batch_reads: bool = False,
) -> ProtocolTransaction:
    selected_sensor = available[sensor_position]
    main_index, sub_index, length = chunks[chunk_position]
    final_chunk = chunk_position + 1 == len(chunks)
    final_sensor = sensor_position + 1 == len(available)

    def consume_chunk(data: bytes) -> SamplePayload | None:
        raw_data[global_offset : global_offset + length] = data
        if not final_chunk:
            return None
        sensor_metadata = metadata[selected_sensor]
        exact_data = bytes(raw_data)
        samples[selected_sensor] = TactileSensorSample(
            metadata=sensor_metadata,
            raw_data=exact_data,
            fields=decode_tactile_fields(
                sensor_metadata.field_descriptors,
                exact_data,
            ),
        )
        if not final_sensor:
            return None
        return SamplePayload(
            semantic=TelemetrySemantic.FORCE,
            sensors=tuple(samples[index] for index in range(1, len(SENSOR_NAMES) + 1)),
            origin=DataOrigin.DEVICE_RESPONSE,
        )

    def next_stage() -> ProtocolTransaction:
        if not final_chunk:
            return _data_chunk_transaction(
                available,
                sensor_position,
                metadata,
                samples,
                chunks=chunks,
                chunk_position=chunk_position + 1,
                raw_data=raw_data,
                global_offset=global_offset + length,
                addressing=addressing,
                batch_reads=batch_reads,
            )
        return _data_select_transaction(
            available,
            sensor_position + 1,
            metadata,
            samples,
            addressing=addressing,
            batch_reads=batch_reads,
        )

    has_next = not (final_chunk and final_sensor)
    return _read_stage(
        key=(
            "read",
            TelemetrySemantic.FORCE,
            "data",
            selected_sensor,
            chunk_position,
        ),
        main_index=main_index,
        sub_index=sub_index,
        length=length,
        on_data=consume_chunk,
        addressing=addressing,
        next_factory=next_stage if has_next else None,
    )


def _read_stage(
    *,
    key: object,
    main_index: int,
    sub_index: int,
    length: int,
    on_data: Callable[[bytes], SamplePayload | SensorInfoResult | None],
    addressing: HOPAddressing,
    next_factory: _NextFactory | None,
) -> ProtocolTransaction:
    assembler = HOPRangeAssembler(
        main_index,
        sub_index=sub_index,
        length=length,
        rts=False,
        response_id=addressing.response_id,
        object_unavailable_is_unsupported=True,
    )

    def consume(message: object) -> ResponseProgress:
        matched, complete = assembler.consume(message)
        if complete is None:
            return ResponseProgress(matched=matched)
        result = on_data(complete)
        return ResponseProgress(
            matched=True,
            complete=True,
            result=result,
        )

    transaction = ProtocolTransaction(
        key=key,
        correlation_key=("hop", addressing.response_id),
        request_messages=(
            build_read_message(
                main_index,
                sub_index=sub_index,
                length=length,
                request_id=addressing.request_id,
                brs=addressing.brs,
                can_fd=addressing.can_fd,
            ),
        ),
        response_timeout_s=_RESPONSE_TIMEOUT_S,
        estimated_duration_s=(
            _FD_SINGLE_FRAGMENT_ESTIMATE_S
            + ((length - 1) // MAX_FRAGMENT_LENGTH) * _FD_ADDITIONAL_FRAGMENT_ESTIMATE_S
            if addressing.can_fd
            else _CLASSIC_STAGE_ESTIMATE_S
        ),
        response_consumer=consume,
        late_response_guard_s=_LATE_RESPONSE_GUARD_S,
        next_transaction_factory=next_factory,
        yield_after_response=next_factory is not None,
    )
    return serialize_classic_read(transaction, addressing)


def _write_stage(
    *,
    key: object,
    sub_index: int,
    payload: bytes,
    addressing: HOPAddressing,
    next_factory: _NextFactory,
) -> ProtocolTransaction:
    assembler = HOPRangeAssembler(
        MI_SENSOR_INFO,
        sub_index=sub_index,
        length=len(payload),
        rts=False,
        response_id=addressing.response_id,
        object_unavailable_is_unsupported=True,
    )

    def consume(message: object) -> ResponseProgress:
        matched, complete = assembler.consume(message)
        if complete is None:
            return ResponseProgress(matched=matched)
        if complete != payload:
            raise ProtocolError("HOP tactile configuration response did not echo value")
        return ResponseProgress(matched=True, complete=True)

    return ProtocolTransaction(
        key=key,
        correlation_key=("hop", addressing.response_id),
        request_messages=(
            build_write_message(
                MI_SENSOR_INFO,
                sub_index=sub_index,
                payload=payload,
                request_id=addressing.request_id,
                brs=addressing.brs,
                can_fd=addressing.can_fd,
            ),
        ),
        response_timeout_s=_RESPONSE_TIMEOUT_S,
        estimated_duration_s=(
            _FD_SINGLE_FRAGMENT_ESTIMATE_S
            if addressing.can_fd
            else _CLASSIC_STAGE_ESTIMATE_S
        ),
        response_consumer=consume,
        late_response_guard_s=_LATE_RESPONSE_GUARD_S,
        next_transaction_factory=next_factory,
        yield_after_response=True,
    )


def _decode_padded_text(data: bytes, label: str) -> str | None:
    try:
        value = data.split(b"\x00", 1)[0].decode("utf-8").strip()
    except UnicodeDecodeError as error:
        raise ProtocolError(f"HOP tactile {label} is not UTF-8") from error
    return value or None


def _decode_descriptor(data: bytes) -> str | None:
    if not data:
        return None
    try:
        value = data.decode("ascii")
    except UnicodeDecodeError as error:
        raise ProtocolError("HOP tactile descriptor is not ASCII") from error
    if not value or "\x00" in value or value.strip() != value:
        raise ProtocolError("HOP tactile descriptor contains invalid padding")
    return value


def _decode_switch(value: int, label: str) -> bool:
    if value not in {0, 1}:
        raise ProtocolError(f"HOP tactile {label} must be zero or one")
    return bool(value)


__all__ = [
    "SENSOR_NAMES",
    "decode_tactile_fields",
    "parse_tactile_descriptor",
    "sensor_data_chunks",
    "tactile_transaction",
]
