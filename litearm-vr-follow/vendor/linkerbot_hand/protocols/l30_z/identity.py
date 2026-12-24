"""Read-only L30 device address, version triplets and factory code."""

from __future__ import annotations

from dataclasses import replace

from ...api._device_info import DeviceInfo, VersionField
from ...api._readings import SampleMeta
from ...api.enums import HandSide
from ...api.errors import IdentityMismatchError, ProtocolError
from ...capabilities.types import DeviceCapabilities
from ..base import IdentityResult, ResponseProgress
from .framing import DEVICE_ADDRESS, PRODUCT_CODE, VERSION


def _version(raw: bytes) -> VersionField:
    major, minor, patch = raw
    return VersionField(
        raw=tuple(raw),
        text=f"V{major}.{minor}.{patch}",
        major=major,
        minor=minor,
        patch=patch,
    )


def _factory_code(payload: bytes) -> str:
    # C0 is an opaque factory string. The LHT30 field layout is not
    # specified for this controller, so never infer serial, origin or side from it.
    try:
        code = payload.rstrip(b"\x00").decode("ascii")
    except UnicodeDecodeError as exc:
        raise ProtocolError("L30 factory code is not ASCII") from exc
    if not code.strip() or not code.isprintable():
        raise ProtocolError("L30 factory code is empty or malformed")
    return code


class IdentityReader:
    """Accumulate exactly one C3 -> C1 -> C0 identity transaction."""

    commands = (DEVICE_ADDRESS, VERSION, PRODUCT_CODE)

    def __init__(self, capabilities: DeviceCapabilities, node_id: int) -> None:
        self._capabilities = capabilities
        self._node_id = node_id
        self._raw: list[bytes] = []

    def consume(self, command: int, payload: bytes) -> ResponseProgress:
        if (
            len(self._raw) >= len(self.commands)
            or command != self.commands[len(self._raw)]
        ):
            raise ProtocolError("out-of-order L30 identity response")
        if command == DEVICE_ADDRESS:
            if len(payload) != 2 or payload[1] not in (0, 1):
                raise ProtocolError("invalid L30 address/side response")
            if payload[0] != self._node_id:
                raise IdentityMismatchError("L30 address disagrees with response ID")
        elif command == VERSION and len(payload) != 9:
            raise ProtocolError("L30 requires PCB, firmware and mechanical versions")
        if command == PRODUCT_CODE:
            return ResponseProgress(
                matched=True, complete=True, result=self._result(payload)
            )
        self._raw.append(payload)
        return ResponseProgress(matched=True, complete=True)

    def _result(self, factory: bytes) -> IdentityResult:
        address, version = self._raw
        code = _factory_code(factory)
        side = HandSide.RIGHT if address[1] else HandSide.LEFT
        pcb, firmware, mechanical = (
            _version(version[offset : offset + 3]) for offset in (0, 3, 6)
        )
        identity = replace(
            self._capabilities.identity,
            verified=True,
            firmware=firmware.text,
            hardware_revision=pcb.text,
            mechanical_revision=mechanical.text,
            product_code=code,
            reported_side=side,
        )
        info = DeviceInfo(
            model="L30",
            serial_number=None,
            product_code=code,
            sensor_variant=None,
            pcb_version=pcb,
            firmware_version=firmware,
            mechanical_version=mechanical,
            side=HandSide.NOT_APPLICABLE,
            reported_side=side,
            raw_identity=address + version + factory,
            meta=SampleMeta.unavailable(),
        )
        return IdentityResult(
            capabilities=replace(self._capabilities, identity=identity),
            device_info=info,
            fingerprint=("l30_z", self._node_id, side.value, code),
        )
