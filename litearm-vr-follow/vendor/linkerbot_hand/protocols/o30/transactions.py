"""O30 installed V25 objects atop the shared HOP endpoint mechanics."""

from ...api._readings import RawNumber
from ...api.enums import HandSide
from ...capabilities.types import CommandSemantic, DeviceCapabilities, TelemetrySemantic
from ..base import ProtocolTransaction
from ..hop.backend import HOPBackend
from ..hop.management import (
    configuration_transaction,
    configuration_write,
    save_transaction,
)
from .control import command_transaction, fault_operation_transaction
from .framing import addressing_for_side
from .telemetry import read_transaction


class O30ProtocolBackend(HOPBackend):
    """Preserve deployed O30 defaults: right ID=1, left ID=2, BRS off."""

    def __init__(
        self,
        side: HandSide,
        *,
        request_id: int | None = None,
        brs: bool = False,
        can_fd: bool = True,
        tactile_batch_reads: bool = True,
    ) -> None:
        super().__init__(
            side,
            request_id=addressing_for_side(side).request_id
            if request_id is None
            else request_id,
            brs=brs,
            can_fd=can_fd,
            tactile_batch_reads=tactile_batch_reads,
        )

    def command_transaction(
        self,
        semantic: CommandSemantic,
        values: tuple[RawNumber, ...],
        capabilities: DeviceCapabilities,
    ) -> ProtocolTransaction:
        return command_transaction(semantic, values, capabilities, self._addressing)

    def read_transaction(
        self, semantic: TelemetrySemantic, capabilities: DeviceCapabilities
    ) -> ProtocolTransaction:
        if semantic is TelemetrySemantic.FORCE:
            return self.sensor_transaction(capabilities)
        return read_transaction(semantic, capabilities, self._addressing)

    def operation_transaction(
        self,
        operation: str,
        capabilities: DeviceCapabilities,
        *,
        values: tuple[RawNumber, ...] = (),
    ) -> ProtocolTransaction:
        if operation == "save_parameters":
            return save_transaction(self._addressing)
        return fault_operation_transaction(
            operation, values, capabilities, self._addressing
        )

    def can_configuration_transaction(self) -> ProtocolTransaction:
        return configuration_transaction(self._addressing)

    def can_configuration_write(
        self, sub_index: int, payload: bytes
    ) -> ProtocolTransaction:
        return configuration_write(self._addressing, sub_index, payload)


__all__ = ["O30ProtocolBackend"]
