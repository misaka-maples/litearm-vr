"""Pure model protocol-profile selection for the Hand SDK runtime."""

from __future__ import annotations

from collections.abc import Callable

from ..api.enums import HandSide, ProtocolKind, TransportKind
from ..api.errors import UnsupportedOperationError, ValidationError
from ..capabilities.types import DeviceCapabilities
from .base import ProtocolBackend
from .l6 import L6ProtocolBackend
from .l20 import L20ProtocolBackend
from .l20lite import L20LiteProtocolBackend
from .l30 import L30ProtocolBackend
from .o6 import O6ProtocolBackend
from .o20 import O20ProtocolBackend
from .o30 import O30ProtocolBackend

ProtocolBackendFactory = Callable[[HandSide], ProtocolBackend]

_BACKEND_FACTORIES: dict[str, ProtocolBackendFactory] = {
    "L6": L6ProtocolBackend,
    "O6": O6ProtocolBackend,
    "L20Lite": L20LiteProtocolBackend,
    "L20": L20ProtocolBackend,
    "O20": O20ProtocolBackend,
    "L30": L30ProtocolBackend,
    "O30": O30ProtocolBackend,
}

_TRANSPORT_KINDS = {
    "L6": TransportKind.CAN,
    "O6": TransportKind.CAN,
    "L20Lite": TransportKind.CAN,
    "L20": TransportKind.CAN,
    "O20": TransportKind.CAN_FD,
    "L30": TransportKind.CAN_FD,
    "O30": TransportKind.CAN_FD,
}


def create_protocol_backend(
    capabilities: DeviceCapabilities,
    *,
    l30_node_id: int | None = None,
    o30_request_id: int | None = None,
    hop_request_id: int | None = None,
    hop_brs: bool = False,
    o30_tactile_batch_reads: bool = True,
    modbus_slave_id: int = 1,
    modbus_matrix_size: tuple[int, int] | None = None,
    modbus_timeout_s: float = 0.2,
    identity_timeout_s: float = 0.2,
) -> ProtocolBackend:
    """Create the stateless backend declared by one capability profile.

    Args:
        capabilities: Declared capabilities selected from the public model and side.

    Returns:
        A stateless protocol transaction factory for the configured endpoint.

    Raises:
        ValidationError: If the profile cannot describe a classic CAN endpoint.
        UnsupportedOperationError: If the model protocol has not been migrated.
    """

    if not isinstance(capabilities, DeviceCapabilities):
        raise ValidationError("capabilities must be DeviceCapabilities")
    if capabilities.model != "L30" and (
        l30_node_id is not None or capabilities.protocol is ProtocolKind.L30_Z
    ):
        raise ValidationError("L30 protocol settings require an L30 profile")
    if capabilities.model == "A30":
        if capabilities.protocol is not ProtocolKind.HOP:
            raise ValidationError("A30 requires protocol='hop'")
        if hop_request_id is None:
            raise ValidationError("A30 requires an explicit hop_request_id")
        if o30_request_id is not None:
            raise ValidationError("o30_request_id is only valid for O30")
        if capabilities.transport.kind not in (TransportKind.CAN_FD, TransportKind.CAN):
            raise ValidationError("HOP requires a supported CAN or CAN FD profile")
        if capabilities.side not in {HandSide.LEFT, HandSide.RIGHT}:
            raise ValidationError("A30 protocol backend has an invalid side")
        from .a30 import A30ProtocolBackend

        return A30ProtocolBackend(
            capabilities.side,
            request_id=hop_request_id,
            brs=hop_brs,
            can_fd=capabilities.transport.kind is TransportKind.CAN_FD,
        )
    if capabilities.protocol is ProtocolKind.MODBUS_RTU:
        from .l6.modbus import L6ModbusBackend
        from .l20.modbus import L20ModbusBackend
        from .o6.modbus import O6ModbusBackend

        if (
            capabilities.model not in {"L6", "O6", "L20"}
            or capabilities.transport.kind is not TransportKind.RS485
        ):
            raise ValidationError("Modbus RTU requires a supported RS485 profile")
        if o30_request_id is not None or hop_request_id is not None or hop_brs:
            raise ValidationError("HOP endpoint settings cannot be used with Modbus")
        if capabilities.model in {"L6", "O6"}:
            if modbus_matrix_size is not None:
                raise ValidationError(
                    f"{capabilities.model} Modbus does not support configuring matrix size"
                )
            backend = L6ModbusBackend if capabilities.model == "L6" else O6ModbusBackend
            return backend(
                slave_id=modbus_slave_id,
                response_timeout_s=modbus_timeout_s,
                identity_timeout_s=identity_timeout_s,
            )
        return L20ModbusBackend(
            slave_id=modbus_slave_id,
            matrix_size=modbus_matrix_size,
            response_timeout_s=modbus_timeout_s,
            identity_timeout_s=identity_timeout_s,
        )
    try:
        factory = _BACKEND_FACTORIES[capabilities.model]
    except KeyError as error:
        raise UnsupportedOperationError(
            f"{capabilities.model} protocol profile is not available",
            operation="open",
            model=capabilities.model,
        ) from error
    if capabilities.protocol is ProtocolKind.HOP and capabilities.model in {"L6", "O6"}:
        from .hop.six_axis import HOPSixAxisBackend

        if o30_request_id is not None:
            raise ValidationError("o30_request_id is only valid for O30")
        if capabilities.transport.kind not in (TransportKind.CAN_FD, TransportKind.CAN):
            raise ValidationError("HOP requires a supported CAN or CAN FD profile")
        return HOPSixAxisBackend(
            capabilities.model,
            capabilities.side,
            request_id=hop_request_id,
            brs=hop_brs,
            can_fd=capabilities.transport.kind is TransportKind.CAN_FD,
        )
    expected_transport = _TRANSPORT_KINDS[capabilities.model]
    classic_o30 = (
        capabilities.model == "O30" and capabilities.transport.kind is TransportKind.CAN
    )
    if capabilities.transport.kind is not expected_transport and not classic_o30:
        raise ValidationError(
            f"{capabilities.model} protocol backend requires "
            f"{expected_transport.value} capabilities"
        )
    valid_sides = (
        {HandSide.NOT_APPLICABLE}
        if capabilities.model == "L30"
        else {HandSide.LEFT, HandSide.RIGHT}
    )
    if capabilities.side not in valid_sides:
        raise ValidationError(
            f"{capabilities.model} protocol backend has an invalid side"
        )
    if hop_request_id is not None or hop_brs:
        if capabilities.model != "O30":
            raise ValidationError("HOP configuration requires a HOP backend")
        if o30_request_id is not None and hop_request_id not in (None, o30_request_id):
            raise ValidationError("conflicting HOP request IDs")
    if capabilities.model == "O30":
        return O30ProtocolBackend(
            capabilities.side,
            request_id=hop_request_id if hop_request_id is not None else o30_request_id,
            brs=hop_brs,
            can_fd=not classic_o30,
            tactile_batch_reads=o30_tactile_batch_reads,
        )
    if o30_request_id is not None:
        raise ValidationError("o30_request_id is only valid for O30")
    if capabilities.model == "L30":
        node_id = 1 if l30_node_id is None else l30_node_id
        if capabilities.protocol is ProtocolKind.L30_Z:
            from .l30_z import L30ZProtocolBackend

            return L30ZProtocolBackend(capabilities.side, node_id=node_id)
        if capabilities.protocol is not ProtocolKind.LEGACY:
            raise ValidationError("unsupported L30 protocol")
        return L30ProtocolBackend(capabilities.side, node_id=node_id)
    return factory(capabilities.side)


__all__ = ["create_protocol_backend"]
