"""L6 RS485 V1.0.0 register profile, independently mapped from classic CAN."""

from __future__ import annotations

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

L6_LAYOUT = JointRegisterLayout(6, (0, 1, 2, 3, 4, 5))
# The sheet ends the cell pool at 122 (65 cells), but also specifies 12x6.
# Firmware 2.4.5 accepts all 72 cells through 129, including one read 56..129.
L6_MATRIX = MatrixRegisterLayout(36, 56, 72, cell_max=255)
L6_IDENTITY = NumericIdentityLayout(
    10, start_address=154, hardware=(9,), firmware=(6, 7, 8), mechanical=()
)


class L6ModbusBackend(ModbusRegisterBackend):
    def __init__(
        self,
        *,
        slave_id: int = 1,
        response_timeout_s: float = 0.2,
        identity_timeout_s: float = 0.2,
    ) -> None:
        super().__init__(
            slave_id=slave_id,
            layout=L6_LAYOUT,
            command_addresses={
                CommandSemantic.ANGLES: 0,
                CommandSemantic.TORQUES: 6,
                CommandSemantic.SPEEDS: 12,
                CommandSemantic.STALL_THRESHOLDS: 18,
                CommandSemantic.STALL_DETECTION_TIMES: 24,
                CommandSemantic.STALL_HOLD_TORQUES: 30,
            },
            telemetry_addresses={
                TelemetrySemantic.ANGLES: (0x04, 0),
                TelemetrySemantic.TORQUES: (0x04, 6),
                TelemetrySemantic.MEASURED_SPEEDS: (0x04, 12),
                TelemetrySemantic.TEMPERATURES: (0x04, 18),
                TelemetrySemantic.FAULTS: (0x04, 24),
                TelemetrySemantic.CURRENTS: (0x04, 30),
                TelemetrySemantic.CONFIGURED_SPEEDS: (0x03, 12),
                TelemetrySemantic.CONFIGURED_ANGLES: (0x03, 0),
                TelemetrySemantic.CONFIGURED_TORQUES: (0x03, 6),
                TelemetrySemantic.STALL_THRESHOLDS: (0x03, 18),
                TelemetrySemantic.STALL_DETECTION_TIMES: (0x03, 24),
                TelemetrySemantic.STALL_HOLD_TORQUES: (0x03, 30),
            },
            response_timeout_s=response_timeout_s,
        )
        self._identity_timeout_s = identity_timeout_s

    def identity_transaction(
        self, capabilities: DeviceCapabilities
    ) -> ProtocolTransaction:
        request = self.request(0x04, 154, 10, timeout_s=self._identity_timeout_s)

        def decode(response: ModbusResponse) -> ResponseProgress:
            return ResponseProgress(
                matched=True,
                complete=True,
                result=numeric_identity(
                    response.registers,
                    layout=L6_IDENTITY,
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
            return self.matrix_transaction(L6_MATRIX)
        return super().read_transaction(semantic, capabilities)
