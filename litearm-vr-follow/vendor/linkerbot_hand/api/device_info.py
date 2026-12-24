"""Readable device identity; original wire evidence stays private."""

from __future__ import annotations

from dataclasses import dataclass, fields

from ._device_info import VersionRaw
from ._sample_view import SampleView
from .enums import HandSide
from .errors import ValidationError
from .readings import SampleMeta


@dataclass(frozen=True, slots=True)
class VersionField(SampleView):
    """The readable version; native components are an explicit diagnostic view."""

    text: str

    def __post_init__(self) -> None:
        if not isinstance(self.text, str) or not self.text:
            raise ValidationError("version text must be a non-empty str")

    @property
    def raw(self) -> VersionRaw | None:
        return self._native("raw")

    @property
    def major(self) -> int | None:
        return self._native("major")

    @property
    def minor(self) -> int | None:
        return self._native("minor")

    @property
    def patch(self) -> int | None:
        return self._native("patch")


@dataclass(frozen=True, slots=True)
class DeviceInfo(SampleView):
    """Low-frequency identity without repeated raw identity representations."""

    model: str
    side: HandSide
    meta: SampleMeta
    serial_number: str | None = None
    pcb_version: VersionField | None = None
    firmware_version: VersionField | None = None
    mechanical_version: VersionField | None = None
    hand_version: VersionField | None = None
    product_code: str | None = None
    sensor_variant: str | None = None
    adapter_board_version: VersionField | None = None
    control_board_version: VersionField | None = None
    bootloader_version: VersionField | None = None
    build_time: str | None = None
    supported_interfaces: str | None = None
    reported_side: HandSide | None = None
    protocol_name: str | None = None
    protocol_version: str | None = None
    power_supply_range: str | None = None
    microcontroller_uid: str | None = None

    def __post_init__(self) -> None:
        if not isinstance(self.model, str) or not self.model:
            raise ValidationError("device model must be a non-empty str")
        if not isinstance(self.side, HandSide):
            raise ValidationError("side must be HandSide")
        if not isinstance(self.meta, SampleMeta):
            raise ValidationError("meta must be SampleMeta")
        if self.reported_side is not None and not isinstance(
            self.reported_side, HandSide
        ):
            raise ValidationError("reported_side must be HandSide or None")
        for field in fields(self):
            name, value = field.name, getattr(self, field.name)
            if value is None or name in {"model", "side", "meta", "reported_side"}:
                continue
            if name.endswith("_version") and name != "protocol_version":
                if not isinstance(value, VersionField):
                    raise ValidationError(f"{name} must be VersionField or None")
            elif not isinstance(value, str) or not value:
                raise ValidationError(f"{name} must be a non-empty str or None")

    @property
    def degrees_of_freedom(self) -> int | None:
        """Explicit identity evidence; static joint layout is in capabilities."""
        return self._native("degrees_of_freedom")

    @property
    def serial_number_parts(self) -> tuple[int, ...] | None:
        """Original serial components, excluded from default serialization."""
        return self._native("serial_number_parts")

    @property
    def identification_method(self) -> str | None:
        """Explicit discovery evidence, excluded from identity business fields."""
        return self._native("identification_method")

    @property
    def raw_identity(self) -> bytes | tuple[int, ...] | None:
        """Explicit verification evidence, excluded from default serialization."""
        return self._native("raw_identity")


__all__ = ["DeviceInfo", "VersionField", "VersionRaw"]
