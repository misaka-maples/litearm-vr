"""Identity decoding with explicit register layouts and conservative evidence."""

from __future__ import annotations

import re
from collections.abc import Hashable
from dataclasses import dataclass, replace
from typing import Literal

from ...api._device_info import DeviceInfo, VersionField
from ...api._readings import SampleMeta
from ...api.enums import HandSide
from ...api.errors import IdentityMismatchError, ProtocolError
from ...capabilities.types import DeviceCapabilities
from ..base import IdentityResult
from ..common.classic_can import FactoryIdentity, parse_factory_identity


@dataclass(frozen=True, slots=True)
class NumericIdentityLayout:
    """DOF, revision, three serial words, L/R, then model-specific versions."""

    register_count: int
    start_address: int
    hardware: tuple[int, ...]
    firmware: tuple[int, ...]
    mechanical: tuple[int, ...]


def numeric_identity(
    registers: tuple[int, ...],
    *,
    layout: NumericIdentityLayout,
    capabilities: DeviceCapabilities,
    endpoint_id: Hashable,
) -> IdentityResult:
    """Recognize the agreed register profile using its ASCII L/R and DOF.

    This is a provisional layout rule, not a globally unique product code.
    Discovery must reject endpoints matching more than one model layout.
    """
    if len(registers) != layout.register_count:
        raise ProtocolError(f"{capabilities.model} identity register count is invalid")
    if registers[0] != len(capabilities.joints):
        raise IdentityMismatchError(
            f"expected six-axis profile, got DOF {registers[0]}"
        )
    side = reported_side(registers[5], capabilities.side)

    def version(offsets: tuple[int, ...]) -> VersionField | None:
        if not offsets:
            return None
        values = tuple(registers[i] for i in offsets)
        return VersionField(
            raw=register_bytes(values),
            text=".".join(map(str, values)),
            major=values[0],
            minor=values[1] if len(values) > 1 else None,
            patch=values[2] if len(values) > 2 else None,
        )

    pcb, firmware, mechanical = (
        version(layout.hardware),
        version(layout.firmware),
        version(layout.mechanical),
    )
    assert pcb is not None and firmware is not None
    serial = "-".join(map(str, registers[2:5]))
    profile = replace(
        capabilities,
        identity=replace(
            capabilities.identity,
            verified=True,
            firmware=firmware.text,
            hardware_revision=pcb.text,
            mechanical_revision=mechanical.text if mechanical else None,
            serial_number=serial,
            reported_side=side,
        ),
    )
    info = DeviceInfo(
        model=profile.model,
        side=side,
        reported_side=side,
        serial_number=serial,
        pcb_version=pcb,
        firmware_version=firmware,
        mechanical_version=mechanical,
        product_code=None,
        sensor_variant=None,
        raw_identity=register_bytes(registers),
        meta=SampleMeta.unavailable(),
        protocol_name="modbus_rtu",
        degrees_of_freedom=registers[0],
        hand_version=version((1,)),
        serial_number_parts=registers[2:5],
        identification_method=f"modbus_direction_register:{layout.start_address + 5}",
    )
    # Hardware/serial are reconnect evidence. Firmware can legitimately change.
    fingerprint = (
        "modbus_rtu",
        endpoint_id,
        registers[:6],
        tuple(registers[i] for i in layout.hardware),
    )
    return IdentityResult(profile, info, fingerprint)


def register_bytes(
    registers: tuple[int, ...], *, word_byteorder: Literal["big", "little"] = "big"
) -> bytes:
    """Preserve register values; string byte order is profile-specific."""
    return b"".join(value.to_bytes(2, word_byteorder) for value in registers)


def reported_side(value: int, configured: HandSide) -> HandSide:
    """Decode a documented ASCII L/R register and reject configuration drift."""
    side = {ord("L"): HandSide.LEFT, ord("R"): HandSide.RIGHT}.get(value)
    if side is None:
        raise ProtocolError("Modbus identity contains an invalid ASCII hand direction")
    if side is not configured:
        raise IdentityMismatchError("reported Modbus side does not match configuration")
    return side


def product_identity(
    registers: tuple[int, ...], *, factory_models: tuple[str, ...], side: HandSide
) -> FactoryIdentity | None:
    """Recognize the observed low-byte-first factory UID; retain unknowns raw.

    Only complete ASCII factory codes with a known model prefix are evidence.
    No inference from a slave address, DOF, substring or the USB adapter is made.
    """
    data = register_bytes(registers, word_byteorder="little").rstrip(b"\x00")
    if not re.fullmatch(
        rb"[A-Z][A-Z0-9]*-[A-Z0-9]+-[A-Z0-9]+-[LR](?:-[A-Z0-9]+){0,3}", data
    ):
        return None
    code = data.decode("ascii")
    if code.split("-", 1)[0] not in factory_models:
        return None
    return parse_factory_identity(
        code, expected_model=factory_models, configured_side=side
    )
