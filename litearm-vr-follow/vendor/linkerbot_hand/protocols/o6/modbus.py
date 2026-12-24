"""O6 RS485 V1.0: FC04 input reads and FC16 holding-register writes."""

from linkerbot_transport.modbus import ModbusResponse

from ...capabilities.types import CommandSemantic, DeviceCapabilities, TelemetrySemantic
from ..base import ProtocolTransaction, ResponseProgress
from ..modbus import (
    JointRegisterLayout,
    MatrixRegisterLayout,
    ModbusRegisterBackend,
    register_transaction,
)
from ..modbus.identity import NumericIdentityLayout, numeric_identity

O6_LAYOUT = JointRegisterLayout(6, (0, 1, 2, 3, 4, 5))
O6_IDENTITY = NumericIdentityLayout(
    15,
    start_address=30,
    hardware=(6, 7, 8),
    firmware=(9, 10, 11),
    mechanical=(12, 13, 14),
)
O6_MATRIX = MatrixRegisterLayout(
    18,
    45,
    225,
    cell_max=255,
    selector_function=0x10,
    read_geometry_first=True,
)


class O6ModbusBackend(ModbusRegisterBackend):
    def __init__(
        self,
        *,
        slave_id: int = 1,
        response_timeout_s: float = 0.2,
        identity_timeout_s: float = 0.2,
    ) -> None:
        super().__init__(
            slave_id=slave_id,
            layout=O6_LAYOUT,
            command_addresses={
                CommandSemantic.ANGLES: 0,
                CommandSemantic.TORQUES: 6,
                CommandSemantic.SPEEDS: 12,
            },
            telemetry_addresses={
                TelemetrySemantic.ANGLES: (0x04, 0),
                TelemetrySemantic.TORQUES: (0x04, 6),
                TelemetrySemantic.MEASURED_SPEEDS: (0x04, 12),
                TelemetrySemantic.TEMPERATURES: (0x04, 18),
                TelemetrySemantic.FAULTS: (0x04, 24),
            },
            response_timeout_s=response_timeout_s,
        )
        self._identity_timeout_s = identity_timeout_s

    def identity_transaction(
        self, capabilities: DeviceCapabilities
    ) -> ProtocolTransaction:
        request = self.request(0x04, 30, 15, timeout_s=self._identity_timeout_s)

        def decode(response: ModbusResponse) -> ResponseProgress:
            return ResponseProgress(
                matched=True,
                complete=True,
                result=numeric_identity(
                    response.registers,
                    layout=O6_IDENTITY,
                    capabilities=capabilities,
                    endpoint_id=self.endpoint_id,
                ),
            )

        return register_transaction(
            request, key=("identity", self.endpoint_id), decode=decode
        )

    def baseline_semantics(
        self, capabilities: DeviceCapabilities
    ) -> tuple[TelemetrySemantic, ...]:
        return (TelemetrySemantic.ANGLES, TelemetrySemantic.FAULTS)

    def read_transaction(
        self, semantic: TelemetrySemantic, capabilities: DeviceCapabilities
    ) -> ProtocolTransaction:
        if semantic is TelemetrySemantic.FORCE:
            return self.matrix_transaction(O6_MATRIX)
        return super().read_transaction(semantic, capabilities)
