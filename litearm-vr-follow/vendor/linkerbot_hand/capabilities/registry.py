"""Pure profile selection for Hand SDK capability declarations."""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import replace

from ..api.enums import HandSide, ProtocolKind, TransportKind
from ..api.errors import ValidationError
from .models import (
    a30_capabilities,
    l6_capabilities,
    l20_capabilities,
    l20lite_capabilities,
    l30_capabilities,
    o6_capabilities,
    o20_capabilities,
    o30_capabilities,
)
from .types import DeviceCapabilities, TelemetrySemantic

SUPPORTED_MODELS = ("L6", "O6", "L20Lite", "L20", "O20", "L30", "O30", "A30")

# Public model spellings only. Historical product-code prefixes are handled by
# each protocol's identity parser, not accepted as configuration aliases.
_ALIASES = {
    "l6": "L6",
    "o6": "O6",
    "l20lite": "L20Lite",
    "l20-lite": "L20Lite",
    "l20": "L20",
    "o20": "O20",
    "l30": "L30",
    "o30": "O30",
    "a30": "A30",
}

_PROFILE_FACTORIES: dict[str, Callable[[HandSide], DeviceCapabilities]] = {
    "L6": l6_capabilities,
    "O6": o6_capabilities,
    "L20Lite": l20lite_capabilities,
    "L20": l20_capabilities,
    "O20": o20_capabilities,
    "L30": l30_capabilities,
    "O30": o30_capabilities,
    "A30": a30_capabilities,
}


def get_declared_capabilities(
    model: str,
    *,
    side: HandSide | str | None = None,
    protocol: ProtocolKind | str | None = None,
    transport_kind: TransportKind | str | None = None,
) -> DeviceCapabilities:
    """Return zero-I/O capability metadata for a configured model.

    Args:
        model: Case-insensitive public model name, or ``l20-lite`` for L20Lite.
            Historical product-code prefixes are not configuration aliases.
        side: ``left`` or ``right`` for sided models. L30 requires omission.
        protocol: Application protocol. Offline L30 metadata keeps the existing
            legacy profile; HandDevice resolves the connected variant on open.
        transport_kind: Optional wire mode; HOP L6/O6/O30/A30 support ``can`` and ``can_fd``.

    Returns:
        An immutable, unverified declared profile.

    Raises:
        ValidationError: If model or side does not identify a valid endpoint.
    """

    canonical = _canonical_model(model)
    if canonical == "L30":
        if side is not None:
            raise ValidationError("L30 must not specify side")
        resolved_side = HandSide.NOT_APPLICABLE
    else:
        if side is None:
            raise ValidationError(f"side is required for {canonical}")
        if isinstance(side, str):
            try:
                side = HandSide(side.lower())
            except ValueError as error:
                raise ValidationError("side must be left or right") from error
        if side not in {HandSide.LEFT, HandSide.RIGHT}:
            raise ValidationError("side must be left or right")
        resolved_side = side
    try:
        selected = (
            ProtocolKind(protocol)
            if protocol is not None
            else (
                ProtocolKind.HOP if canonical in {"O30", "A30"} else ProtocolKind.LEGACY
            )
        )
    except (ValueError, TypeError) as error:
        raise ValidationError(
            "protocol must be legacy, hop, modbus_rtu or l30_z"
        ) from error
    if selected is ProtocolKind.L30_Z:
        if canonical != "L30":
            raise ValidationError(f"{canonical} does not support l30_z")
        from .models.l30_z import declared_capabilities as l30_z_profile

        return _with_transport(l30_z_profile(resolved_side), transport_kind)
    if selected is ProtocolKind.MODBUS_RTU:
        # New models add their own register/capability profile here; the serial
        # bus and register transaction helpers remain model-independent.
        from .models.l6_modbus import declared_capabilities as l6_modbus
        from .models.l20_modbus import declared_capabilities as l20_modbus
        from .models.o6_modbus import declared_capabilities as o6_modbus

        modbus_profiles = {"L6": l6_modbus, "O6": o6_modbus, "L20": l20_modbus}
        if canonical not in modbus_profiles:
            raise ValidationError(f"{canonical} does not yet support modbus_rtu")
        return _with_transport(
            modbus_profiles[canonical](resolved_side), transport_kind
        )
    if selected is ProtocolKind.HOP and canonical in {"L6", "O6"}:
        from .models.hop_six import declared_capabilities

        capabilities = declared_capabilities(canonical, resolved_side)
        return _with_transport(capabilities, transport_kind)
    expected = ProtocolKind.HOP if canonical in {"O30", "A30"} else ProtocolKind.LEGACY
    if selected is not expected:
        raise ValidationError(f"{canonical} does not support {selected.value}")
    capabilities = _PROFILE_FACTORIES[canonical](resolved_side)
    return _with_transport(capabilities, transport_kind)


def _with_transport(
    capabilities: DeviceCapabilities, transport_kind: TransportKind | str | None
) -> DeviceCapabilities:
    if transport_kind is None:
        return capabilities
    try:
        kind = TransportKind(transport_kind)
    except (ValueError, TypeError) as error:
        raise ValidationError("transport_kind must be can, can_fd or rs485") from error
    if (
        capabilities.model in {"L6", "O6", "O30", "A30"}
        and capabilities.protocol is ProtocolKind.HOP
        and kind is TransportKind.CAN
    ):
        return replace(
            capabilities,
            telemetry=tuple(
                replace(
                    value,
                    estimated_transaction_s=0.016
                    if value.semantic
                    in (TelemetrySemantic.POSITION_KP, TelemetrySemantic.POSITION_KD)
                    else 0.008,
                )
                if capabilities.model in {"L6", "O6"}
                and value.semantic is not TelemetrySemantic.FORCE
                else value
                for value in capabilities.telemetry
            ),
            transport=replace(
                capabilities.transport,
                kind=kind,
                data_bitrate=None,
                addressing_note=(
                    "HOP explicit standard request ID required; "
                    "response=request|0x400. Classic CAN; "
                    "at most five payload bytes per frame; BRS unavailable."
                    if capabilities.model == "A30"
                    else "HOP configurable standard request ID; response=request|0x400. "
                    "L6/O6 default to request ID 1 for both sides. "
                    "O30 defaults to right 1, left 2. Classic CAN, default 1 Mbit/s; "
                    "at most five payload bytes per frame; BRS unavailable."
                ),
            ),
        )
    if kind is not capabilities.transport.kind:
        raise ValidationError(f"{capabilities.model} does not support {kind.value}")
    return capabilities


def _canonical_model(model: object) -> str:
    if not isinstance(model, str):
        raise ValidationError("model must be str")
    canonical = _ALIASES.get(model.lower())
    if canonical is None:
        raise ValidationError(f"unsupported hand model {model!r}")
    return canonical


__all__ = [
    "SUPPORTED_MODELS",
    "get_declared_capabilities",
]
