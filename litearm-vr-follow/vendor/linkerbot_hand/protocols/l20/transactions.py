"""L20 protocol backend."""

from ...api.enums import HandSide
from ...capabilities.types import DeviceCapabilities, TelemetrySemantic
from ..base import ProtocolTransaction, SensorInfoResult
from ..common.classic_can import classic_route
from ..common.classic_multi_axis import ClassicMultiAxisBackend
from .codec import (
    BASELINE_SEMANTICS,
    CLEAR_FAULT_PAYLOADS,
    COMMAND_LAYOUTS,
    CONFIG_TELEMETRY,
    TELEMETRY_LAYOUTS,
    decode_fault_statuses,
)
from .identity import l20_identity_transaction
from .tactile import L20TactileReader


class L20ProtocolBackend(ClassicMultiAxisBackend):
    """Classic L20 endpoint with connection-local sensor metadata."""

    def __init__(self, side: HandSide) -> None:
        super().__init__(
            route=classic_route(side),
            identity_transaction=l20_identity_transaction,
            command_layouts=COMMAND_LAYOUTS,
            telemetry_layouts=TELEMETRY_LAYOUTS,
            baseline=BASELINE_SEMANTICS,
            operation_payloads={"clear_faults": CLEAR_FAULT_PAYLOADS},
            config_telemetry=CONFIG_TELEMETRY,
            decode_fault_statuses=decode_fault_statuses,
            firmware_optional_reads=(
                TelemetrySemantic.MEASURED_SPEEDS,
                TelemetrySemantic.TEMPERATURES,
            ),
        )
        self._tactile = L20TactileReader(self._route)

    def identity_transaction(
        self, capabilities: DeviceCapabilities
    ) -> ProtocolTransaction:
        if not capabilities.identity.verified:
            self._tactile.reset()
        return super().identity_transaction(capabilities)

    def sensor_info_transaction(
        self, capabilities: DeviceCapabilities
    ) -> ProtocolTransaction | SensorInfoResult:
        return self._tactile.sensor_info_transaction(capabilities)

    def read_transaction(
        self,
        semantic: TelemetrySemantic,
        capabilities: DeviceCapabilities,
    ) -> ProtocolTransaction:
        """Build a vector read or one complete five-finger tactile read."""

        if semantic is TelemetrySemantic.FORCE:
            return self._tactile.transaction(capabilities)
        return super().read_transaction(semantic, capabilities)


__all__ = ["L20ProtocolBackend"]
