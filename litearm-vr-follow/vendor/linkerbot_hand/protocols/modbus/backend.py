"""Model-independent RTU transaction building; no L20 register addresses here."""

from __future__ import annotations

from collections.abc import Callable, Mapping
from dataclasses import dataclass, replace

from linkerbot_transport.modbus import ModbusRequest, ModbusResponse, ModbusRouteKey

from ...api._readings import RawNumber, TactileMatrix
from ...api.enums import DataOrigin
from ...api.errors import ProtocolError, UnsupportedOperationError, ValidationError
from ...capabilities.types import CommandSemantic, DeviceCapabilities, TelemetrySemantic
from ..base import (
    NextTransactionFactory,
    ProtocolTransaction,
    ResponseProgress,
    SamplePayload,
)


@dataclass(frozen=True, slots=True)
class JointRegisterLayout:
    """Public channel index to offset in one contiguous register block."""

    register_count: int
    offsets: tuple[int, ...]

    def __post_init__(self) -> None:
        if type(self.register_count) is not int or not 1 <= self.register_count <= 123:
            raise ValidationError("register_count must be within 1..123")
        if (
            not isinstance(self.offsets, tuple)
            or not self.offsets
            or any(
                type(i) is not int or not 0 <= i < self.register_count
                for i in self.offsets
            )
            or len(set(self.offsets)) != len(self.offsets)
        ):
            raise ValidationError("layout offsets must be unique register offsets")

    def encode(self, values: tuple[RawNumber, ...]) -> tuple[int, ...]:
        if len(values) != len(self.offsets):
            raise ValidationError("command length does not match register layout")
        registers = [0] * self.register_count
        for offset, value in zip(self.offsets, values, strict=True):
            if type(value) is not int or not 0 <= value <= 65535:
                raise ValidationError("register values must be unsigned 16-bit ints")
            registers[offset] = value
        return tuple(registers)

    def decode(self, registers: tuple[int, ...]) -> tuple[int, ...]:
        if len(registers) != self.register_count:
            raise ProtocolError("response length does not match register layout")
        return tuple(registers[offset] for offset in self.offsets)


@dataclass(frozen=True, slots=True)
class MatrixRegisterLayout:
    """A selector followed by input selector, packed dimensions and cells."""

    selector_address: int
    input_address: int
    max_cells: int
    size_address: int | None = None
    cell_max: int = 65535
    selector_function: int = 0x06
    read_geometry_first: bool = False


def register_transaction(
    request: ModbusRequest,
    *,
    key: object,
    decode: Callable[[ModbusResponse], ResponseProgress] | None = None,
    acknowledged: bool = False,
    next_transaction: ProtocolTransaction | None = None,
    next_transaction_factory: NextTransactionFactory | None = None,
) -> ProtocolTransaction:
    """Associate replies with one bus-owned request, preserving device errors."""

    def consume(message: object) -> ResponseProgress:
        if not isinstance(message, ModbusResponse) or message.request is not request:
            return ResponseProgress(matched=False)
        message.raise_for_exception()
        if decode is not None:
            return decode(message)
        return ResponseProgress(matched=True, complete=True, acknowledged=acknowledged)

    # The transport owns bus exclusion and drains late traffic after timeouts.
    # Request object identity also prevents an old routed reply from matching
    # another local transaction; RTU itself has no on-wire request sequence.
    return ProtocolTransaction(
        key=key,
        correlation_key=("modbus", request.route_key),
        request_messages=(request,),
        response_timeout_s=request.response_timeout_s,
        estimated_duration_s=0.012,
        response_consumer=consume,
        response_acknowledges_command=acknowledged,
        next_transaction=next_transaction,
        next_transaction_factory=next_transaction_factory,
    )


class ModbusRegisterBackend:
    """Shared vector reads/writes; models supply layout, addresses and identity.

    Additional RS485 protocols can use the serial backend without this class;
    additional Modbus models only supply their register profile and decoders.
    """

    def __init__(
        self,
        *,
        slave_id: int,
        layout: JointRegisterLayout,
        command_addresses: Mapping[CommandSemantic, int],
        telemetry_addresses: Mapping[TelemetrySemantic, tuple[int, int]],
        response_timeout_s: float,
        telemetry_layouts: Mapping[TelemetrySemantic, JointRegisterLayout]
        | None = None,
    ) -> None:
        self._route = ModbusRouteKey(slave_id)
        self._layout = layout
        self._command_addresses = dict(command_addresses)
        self._telemetry_addresses = dict(telemetry_addresses)
        self._response_timeout_s = response_timeout_s
        self._telemetry_layouts = dict(telemetry_layouts or {})

    @property
    def endpoint_id(self) -> ModbusRouteKey:
        return self._route

    @property
    def route_keys(self) -> tuple[ModbusRouteKey, ...]:
        return (self._route,)

    def request(
        self,
        function: int,
        address: int,
        count: int = 1,
        values: tuple[int, ...] = (),
        *,
        timeout_s: float | None = None,
    ) -> ModbusRequest:
        return ModbusRequest(
            self._route.slave_id,
            function,
            address,
            count,
            values,
            self._response_timeout_s if timeout_s is None else timeout_s,
        )

    def command_transaction(
        self,
        semantic: CommandSemantic,
        values: tuple[RawNumber, ...],
        capabilities: DeviceCapabilities,
    ) -> ProtocolTransaction:
        address = self._command_addresses.get(semantic)
        if address is None or capabilities.command(semantic) is None:
            raise UnsupportedOperationError(
                f"unsupported Modbus command {semantic.value}"
            )
        request = self.request(
            0x10, address, self._layout.register_count, self._layout.encode(values)
        )
        return register_transaction(request, key=("write", semantic), acknowledged=True)

    def read_transaction(
        self,
        semantic: TelemetrySemantic,
        capabilities: DeviceCapabilities,
    ) -> ProtocolTransaction:
        spec = self._telemetry_addresses.get(semantic)
        if spec is None or capabilities.telemetry_channel(semantic) is None:
            raise UnsupportedOperationError(
                f"unsupported Modbus telemetry {semantic.value}"
            )
        function, address = spec
        layout = self._telemetry_layouts.get(semantic, self._layout)
        request = self.request(function, address, layout.register_count)

        def decode(response: ModbusResponse) -> ResponseProgress:
            raw = layout.decode(response.registers)
            payload = self.vector_payload(semantic, raw, capabilities)
            return ResponseProgress(matched=True, complete=True, result=payload)

        return register_transaction(request, key=("read", semantic), decode=decode)

    def vector_payload(
        self,
        semantic: TelemetrySemantic,
        raw: tuple[int, ...],
        capabilities: DeviceCapabilities,
    ) -> SamplePayload:
        channel = capabilities.telemetry_channel(semantic)
        assert channel is not None
        in_range = channel.raw_range is None or all(
            channel.raw_range.contains(v) for v in raw
        )
        return SamplePayload(
            semantic,
            raw=raw,
            within_declared_range=in_range,
            origin=DataOrigin.DEVICE_CONFIG_RESPONSE
            if self._telemetry_addresses[semantic][0] == 0x03
            else DataOrigin.DEVICE_RESPONSE,
        )

    def operation_transaction(
        self,
        operation: str,
        capabilities: DeviceCapabilities,
    ) -> ProtocolTransaction:
        raise UnsupportedOperationError(f"unsupported Modbus operation {operation}")

    def matrix_transaction(
        self,
        layout: MatrixRegisterLayout,
        *,
        size: tuple[int, int] | None = None,
    ) -> ProtocolTransaction:
        """Read five fingers atomically, yielding only between complete fingers."""
        if size is not None and (
            layout.size_address is None or size[0] * size[1] > layout.max_cells
        ):
            raise ValidationError("matrix output size is unsupported by this profile")
        if layout.read_geometry_first:
            return self._variable_matrix_transaction(layout)
        matrices: list[TactileMatrix] = []
        fingers = ("thumb", "index", "middle", "ring", "pinky")
        following: ProtocolTransaction | None = None
        read_count = 2 + (layout.max_cells if size is None else size[0] * size[1])
        for index in range(5, 0, -1):
            request = self.request(0x04, layout.input_address, read_count)

            def decode(
                response: ModbusResponse, sensor: int = index
            ) -> ResponseProgress:
                registers = response.registers
                if len(registers) != read_count:
                    raise ProtocolError("matrix response length does not match request")
                if registers[0] != sensor:
                    raise ProtocolError(
                        f"matrix selector not ready: requested {sensor}, got {registers[0]}"
                    )
                rows, columns = (registers[1] >> 4) & 15, registers[1] & 15
                # The profiles define only the low byte of the size register.
                if not rows or not columns or rows * columns > layout.max_cells:
                    raise ProtocolError("invalid matrix dimensions returned by device")
                if size is not None and (rows, columns) != size:
                    raise ProtocolError("matrix output dimensions have not applied")
                data = registers[2 : 2 + rows * columns]
                if len(data) != rows * columns or any(
                    v > layout.cell_max for v in data
                ):
                    raise ProtocolError("invalid matrix cells returned by device")
                matrices.append(
                    TactileMatrix(
                        fingers[sensor - 1],
                        rows,
                        columns,
                        tuple(
                            tuple(data[r * columns : (r + 1) * columns])
                            for r in range(rows)
                        ),
                    )
                )
                return ResponseProgress(
                    matched=True,
                    complete=True,
                    result=SamplePayload(
                        TelemetrySemantic.FORCE, tactile=tuple(matrices)
                    )
                    if sensor == 5
                    else None,
                )

            read = register_transaction(
                request,
                key=("matrix", index),
                decode=decode,
                next_transaction=following,
            )
            if following is not None:
                read = replace(read, yield_after_response=True)
            if size is not None:
                assert layout.size_address is not None
                rows, columns = size
                configure = self.request(
                    0x06, layout.size_address, values=((rows << 4) | columns,)
                )
                read = register_transaction(
                    configure, key=("matrix-size", index), next_transaction=read
                )
            select = self.request(
                layout.selector_function, layout.selector_address, values=(index,)
            )
            following = register_transaction(
                select, key=("matrix-select", index), next_transaction=read
            )
        assert following is not None
        return following

    def _variable_matrix_transaction(
        self, layout: MatrixRegisterLayout
    ) -> ProtocolTransaction:
        """Read metadata before cells; chunk at the FC04 limit of 125 words."""
        matrices: list[TactileMatrix] = []
        fingers = ("thumb", "index", "middle", "ring", "pinky")

        def finger(sensor: int) -> ProtocolTransaction:
            geometry: tuple[int, int] | None = None
            cells: list[int] = []

            def data_transaction(offset: int) -> ProtocolTransaction:
                assert geometry is not None
                rows, columns = geometry
                count = min(125, rows * columns - offset)
                request = self.request(0x04, layout.input_address + 2 + offset, count)
                final_chunk = offset + count == rows * columns

                def decode_data(response: ModbusResponse) -> ResponseProgress:
                    data = response.registers
                    if len(data) != count or any(v > layout.cell_max for v in data):
                        raise ProtocolError("invalid matrix cells returned by device")
                    cells.extend(data)
                    if final_chunk:
                        matrices.append(
                            TactileMatrix(
                                fingers[sensor - 1],
                                rows,
                                columns,
                                tuple(
                                    tuple(cells[r * columns : (r + 1) * columns])
                                    for r in range(rows)
                                ),
                            )
                        )
                    return ResponseProgress(
                        matched=True,
                        complete=True,
                        result=SamplePayload(
                            TelemetrySemantic.FORCE, tactile=tuple(matrices)
                        )
                        if final_chunk and sensor == 5
                        else None,
                    )

                def next_stage() -> ProtocolTransaction | None:
                    if not final_chunk:
                        return data_transaction(offset + count)
                    return finger(sensor + 1) if sensor < 5 else None

                transaction = register_transaction(
                    request,
                    key=("matrix-data", sensor, offset),
                    decode=decode_data,
                    next_transaction_factory=next_stage,
                )
                return replace(
                    transaction, yield_after_response=final_chunk and sensor < 5
                )

            def decode_geometry(response: ModbusResponse) -> ResponseProgress:
                nonlocal geometry
                registers = response.registers
                if len(registers) != 2:
                    raise ProtocolError("invalid matrix metadata response length")
                if registers[0] != sensor:
                    raise ProtocolError(
                        f"matrix selector not ready: requested {sensor}, got {registers[0]}"
                    )
                rows, columns = (registers[1] >> 4) & 15, registers[1] & 15
                if not rows or not columns or rows * columns > layout.max_cells:
                    raise ProtocolError("invalid matrix dimensions returned by device")
                geometry = (rows, columns)
                return ResponseProgress(matched=True, complete=True)

            metadata = register_transaction(
                self.request(0x04, layout.input_address, 2),
                key=("matrix-metadata", sensor),
                decode=decode_geometry,
                next_transaction_factory=lambda: data_transaction(0),
            )
            return register_transaction(
                self.request(
                    layout.selector_function, layout.selector_address, values=(sensor,)
                ),
                key=("matrix-select", sensor),
                next_transaction=metadata,
            )

        return finger(1)

    def decode_report(
        self,
        message: object,
        capabilities: DeviceCapabilities,
    ) -> tuple[SamplePayload, ...]:
        # Modbus slaves never publish unsolicited device state.
        return ()
