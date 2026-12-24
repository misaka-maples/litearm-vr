"""O6 protocol backend for control and fixed-width state transactions."""

from __future__ import annotations

from ...api._readings import RawNumber
from ...api.enums import HandSide
from ...capabilities.types import (
    CommandSemantic,
    DeviceCapabilities,
    TelemetrySemantic,
)
from ..base import ProtocolTransaction, SamplePayload
from ..common.classic_can import classic_route, matching_data
from ..common.classic_management import (
    configuration_transaction,
    save_parameters_transaction,
)
from ..common.six_axis import ClassicSixAxisBackend
from .codec import (
    BASELINE_SEMANTICS,
    COMMAND_OPCODES,
    CONFIG_TELEMETRY,
    TELEMETRY_OPCODES,
    decode_fault_statuses,
)
from .identity import o6_identity_transaction
from .tactile import o6_tactile_transaction

# Keep response semantics explicit; opcodes remain in the model codec.
_CONFIGURATION_RESPONSES = {
    CommandSemantic.CURRENT_LIMITS: TelemetrySemantic.CURRENT_LIMITS,
    CommandSemantic.SPEEDS: TelemetrySemantic.CONFIGURED_SPEEDS,
    CommandSemantic.ACCELERATIONS: (TelemetrySemantic.CONFIGURED_ACCELERATIONS),
    CommandSemantic.STALL_THRESHOLDS: TelemetrySemantic.STALL_THRESHOLDS,
    CommandSemantic.STALL_DETECTION_TIMES: (TelemetrySemantic.STALL_DETECTION_TIMES),
    CommandSemantic.STALL_HOLD_CURRENTS: (TelemetrySemantic.STALL_HOLD_CURRENTS),
}


class O6ProtocolBackend(ClassicSixAxisBackend):
    """Stateless transaction profile for one configured O6 endpoint."""

    def __init__(self, side: HandSide) -> None:
        super().__init__(
            route=classic_route(side),
            identity_transaction=o6_identity_transaction,
            command_opcodes=COMMAND_OPCODES,
            telemetry_opcodes=TELEMETRY_OPCODES,
            baseline=BASELINE_SEMANTICS,
            config_telemetry=CONFIG_TELEMETRY,
            decode_fault_statuses=decode_fault_statuses,
            firmware_optional_reads=(
                TelemetrySemantic.CONFIGURED_SPEEDS,
                TelemetrySemantic.CONFIGURED_ACCELERATIONS,
                TelemetrySemantic.TEMPERATURES,
                TelemetrySemantic.STALL_DETECTION_TIMES,
                TelemetrySemantic.STALL_THRESHOLDS,
                TelemetrySemantic.STALL_HOLD_CURRENTS,
            ),
        )

    def read_transaction(
        self,
        semantic: TelemetrySemantic,
        capabilities: DeviceCapabilities,
    ) -> ProtocolTransaction:
        """Build fixed-width state or one complete O6 tactile read."""

        if semantic is TelemetrySemantic.FORCE:
            return o6_tactile_transaction(capabilities)
        return super().read_transaction(semantic, capabilities)

    def command_transaction(
        self,
        semantic: CommandSemantic,
        values: tuple[RawNumber, ...],
        capabilities: DeviceCapabilities,
    ) -> ProtocolTransaction:
        """Build ordinary angle writes or response-gated configuration writes."""

        echoed = _CONFIGURATION_RESPONSES.get(semantic)
        if echoed is not None:
            return configuration_transaction(
                semantic,
                echoed,
                COMMAND_OPCODES[semantic],
                values,
                capabilities,
            )
        return super().command_transaction(semantic, values, capabilities)

    def decode_report(
        self,
        message: object,
        capabilities: DeviceCapabilities,
    ) -> tuple[SamplePayload, ...]:
        """Ignore ambiguous current/limit replies without a matching transaction."""

        data = matching_data(message, self.endpoint_id)
        if data and data[0] == TELEMETRY_OPCODES[TelemetrySemantic.CURRENTS]:
            # Query replies are measured current; write replies are limits.
            # Their identical wire layout cannot identify unsolicited 0x02 data.
            return ()
        return super().decode_report(message, capabilities)

    def operation_transaction(
        self,
        operation: str,
        capabilities: DeviceCapabilities,
    ) -> ProtocolTransaction:
        """Build acknowledged parameter save or reject unsupported maintenance."""

        if operation == "save_parameters":
            return save_parameters_transaction(capabilities)
        return super().operation_transaction(operation, capabilities)


__all__ = ["O6ProtocolBackend"]
