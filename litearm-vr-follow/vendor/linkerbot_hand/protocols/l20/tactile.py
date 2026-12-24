"""L20V10 sensor type discovery and matrix/resultant reads (2026-05-28)."""

from __future__ import annotations

from dataclasses import replace

from linkerbot_transport import CANRouteKey

from ...api._readings import (
    TactileFieldDescriptor,
    TactileFieldSample,
    TactileSensorMetadata,
    TactileSensorSample,
)
from ...api.errors import ProtocolError, UnsupportedOperationError
from ...capabilities.types import DeviceCapabilities, TelemetrySemantic
from ..base import (
    ProtocolTransaction,
    ResponseProgress,
    SamplePayload,
    SensorInfoResult,
)
from ..common.classic_can import build_classic_message, matching_data
from ..common.tactile import TactileAssembler

_SENSOR_TYPES = (
    "NO_SENSOR",
    "TS_GATHER",
    "HWK",
    "FL",
    "TS",
    "TSSP_JZG",
    "TS_UART",
    "TSSP_HWK",
)


class L20TactileReader:
    """Cache only static sensor metadata; every read owns its assembly state."""

    def __init__(self, route: CANRouteKey) -> None:
        self._route = route
        self._sensor_type: int | None = None
        self._metadata: tuple[TactileSensorMetadata, ...] = ()

    def reset(self) -> None:
        """Re-discover the sensor after every identity/connection handshake."""
        self._sensor_type = None
        self._metadata = ()

    def transaction(self, capabilities: DeviceCapabilities) -> ProtocolTransaction:
        info = self.sensor_info_transaction(capabilities)
        firmware = capabilities.identity.firmware
        legacy = firmware is not None and tuple(map(int, firmware.split("."))) < (
            1,
            0,
            10,
        )
        if isinstance(info, SensorInfoResult):
            return self._matrix_transaction(capabilities, legacy=legacy)
        return replace(
            info,
            next_transaction_factory=lambda: self._matrix_transaction(capabilities),
        )

    def sensor_info_transaction(
        self, capabilities: DeviceCapabilities
    ) -> ProtocolTransaction | SensorInfoResult:
        telemetry = capabilities.telemetry_channel(TelemetrySemantic.FORCE)
        if telemetry is None or not telemetry.device_queried:
            raise UnsupportedOperationError(
                "L20 profile does not support tactile queries"
            )
        firmware = capabilities.identity.firmware
        legacy = firmware is not None and tuple(map(int, firmware.split("."))) < (
            1,
            0,
            10,
        )
        if legacy or self._sensor_type is not None:
            return self._sensor_info(capabilities)

        def consume(message: object) -> ResponseProgress:
            data = matching_data(message, self._route)
            if not data or data[0] != 0xB0:
                return ResponseProgress(matched=False)
            if len(data) != 2 or data[1] >= len(_SENSOR_TYPES):
                raise ProtocolError("L20 B0 must return one defined sensor type byte")
            self._sensor_type = data[1]
            return ResponseProgress(
                matched=True, complete=True, result=self._sensor_info(capabilities)
            )

        return ProtocolTransaction(
            key=("read", TelemetrySemantic.FORCE),
            correlation_key=("l20_sensor_type", self._route),
            request_messages=(build_classic_message(self._route, b"\xb0"),),
            response_timeout_s=0.15,
            estimated_duration_s=0.002,
            response_consumer=consume,
            late_response_guard_s=0.1,
            firmware_optional=True,
        )

    def _sensor_info(self, capabilities: DeviceCapabilities) -> SensorInfoResult:
        if not self._metadata:
            telemetry = capabilities.telemetry_channel(TelemetrySemantic.FORCE)
            assert telemetry is not None
            sensor_type = self._sensor_type
            type_name = "UNKNOWN" if sensor_type is None else _SENSOR_TYPES[sensor_type]
            self._metadata = tuple(
                _metadata(index, name, type_name, sensor_type == 2)
                if sensor_type not in (0, 5, 7)
                else TactileSensorMetadata(
                    index,
                    name,
                    type_name,
                    None,
                    0,
                    0,
                    0,
                    0,
                    0,
                    False,
                    False,
                    None,
                    (),
                    0,
                )
                for index, name in enumerate(telemetry.channels, start=1)
            )
        return SensorInfoResult(self._metadata)

    def _matrix_transaction(
        self, capabilities: DeviceCapabilities, *, legacy: bool = False
    ) -> ProtocolTransaction:
        sensor_type = self._sensor_type
        if sensor_type == 0:
            raise UnsupportedOperationError("L20 reports NO_SENSOR")
        if sensor_type in (5, 7):
            raise UnsupportedOperationError(
                f"L20 {_SENSOR_TYPES[sensor_type]} response framing is not yet "
                "verified; a legacy matrix layout must not be substituted"
            )
        assert sensor_type is not None or legacy
        telemetry = capabilities.telemetry_channel(TelemetrySemantic.FORCE)
        assert telemetry is not None
        with_resultant = not legacy and sensor_type == 2
        self._sensor_info(capabilities)
        metadata = self._metadata
        assembler = TactileAssembler(
            route=self._route, finger_names=telemetry.channels, rows=12, columns=6
        )
        trailers: dict[int, bytes] = {}
        completed_rows: set[int] = set()
        matrices = ()
        next_transaction = None
        for opcode in reversed(range(0xB1, 0xB6)):
            final = next_transaction is None

            def consume(
                message: object, *, expected: int = opcode, publish: bool = final
            ) -> ResponseProgress:
                nonlocal matrices
                data = matching_data(message, self._route)
                if not data or data[0] != expected:
                    return ResponseProgress(matched=False)
                if len(data) >= 2 and data[1] == 0xFF:
                    if not with_resultant:
                        return ResponseProgress(matched=False)
                    if len(data) != 4:
                        raise ProtocolError(
                            "L20 resultant trailer must contain 4 bytes"
                        )
                    previous = trailers.get(expected)
                    if previous is not None and previous != data[2:]:
                        raise ProtocolError("L20 resultant conflicts with a duplicate")
                    trailers[expected] = data[2:]
                else:
                    progress = assembler.offer(message, expected_opcode=expected)
                    if progress.finger_complete:
                        completed_rows.add(expected)
                    if progress.matrices is not None:
                        matrices = progress.matrices
                complete = expected in completed_rows and (
                    not with_resultant or expected in trailers
                )
                if not complete or not publish:
                    return ResponseProgress(matched=True, complete=complete)
                sensors = []
                for code, matrix, sensor_metadata in zip(
                    range(0xB1, 0xB6), matrices, metadata, strict=True
                ):
                    values = tuple(value for row in matrix.raw for value in row)
                    fields = [
                        TactileFieldSample(sensor_metadata.field_descriptors[0], values)
                    ]
                    raw_data = bytes(int(value) for value in values)
                    if with_resultant:
                        raw_data += trailers[code]
                        fields.append(
                            TactileFieldSample(
                                sensor_metadata.field_descriptors[1],
                                (int.from_bytes(trailers[code], "little"),),
                            )
                        )
                    sensors.append(
                        TactileSensorSample(sensor_metadata, raw_data, tuple(fields))
                    )
                return ResponseProgress(
                    matched=True,
                    complete=True,
                    result=SamplePayload(
                        semantic=TelemetrySemantic.FORCE, sensors=tuple(sensors)
                    ),
                )

            next_transaction = ProtocolTransaction(
                key=("read", TelemetrySemantic.FORCE),
                correlation_key=("l20_tactile", self._route, opcode),
                request_messages=(
                    build_classic_message(self._route, bytes((opcode, 0xC6))),
                ),
                response_timeout_s=0.15,
                estimated_duration_s=telemetry.estimated_transaction_s / 5,
                response_consumer=consume,
                next_transaction=next_transaction,
                yield_after_response=not final,
                late_response_guard_s=0.1,
                firmware_optional=True,
            )
        assert next_transaction is not None
        return next_transaction


def _metadata(
    selector: int, name: str, sensor_type: str, with_resultant: bool
) -> TactileSensorMetadata:
    fields = (TactileFieldDescriptor("fn", "uint8", 72, 0, 72),)
    if with_resultant:
        fields += (TactileFieldDescriptor("fns", "uint16", 1, 72, 2),)
    return TactileSensorMetadata(
        selected_sensor=selector,
        sensor_name=name,
        sensor_type=sensor_type,
        data_unit="count",
        data_range=255,
        maximum_rows=12,
        maximum_columns=6,
        requested_rows=12,
        requested_columns=6,
        valid_data_position_mode=False,
        rectangle_fill=True,
        descriptor_text="fn:uint8[72]" + (";fns:uint16[1]" if with_resultant else ""),
        field_descriptors=fields,
        total_data_length=74 if with_resultant else 72,
    )
