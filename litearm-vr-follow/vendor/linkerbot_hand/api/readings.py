"""Minimal immutable business samples returned by the public SDK facade."""

from __future__ import annotations

from dataclasses import dataclass
from dataclasses import field as dataclass_field
from typing import cast

from ._force_names import validate_force_field
from ._readings import (
    RawNumber,
    TactileFieldDescriptor,
    TactileFieldSample,
    TactileMatrix,
    TactileSensorMetadata,
    TactileSensorSample,
    TactileValue,
    _is_finite_number,
)
from ._sample_view import SampleView
from .errors import ValidationError
from .faults import describe_fault
from .time import SampleTimestamp


@dataclass(frozen=True, slots=True)
class SampleMeta:
    """Identity and collection time of one successful channel sample."""

    sequence: int
    collected_at: SampleTimestamp

    def __post_init__(self) -> None:
        if type(self.sequence) is not int or self.sequence <= 0:
            raise ValidationError("sample sequence must be a positive int")
        if not isinstance(self.collected_at, SampleTimestamp):
            raise ValidationError("collected_at must be SampleTimestamp")


@dataclass(frozen=True, slots=True)
class _RawVectorSample(SampleView):
    raw: tuple[RawNumber, ...]
    meta: SampleMeta
    unit: str | None = dataclass_field(default=None, kw_only=True)

    def __post_init__(self) -> None:
        if (
            not isinstance(self.raw, tuple)
            or not self.raw
            or any(not _is_finite_number(value) for value in self.raw)
        ):
            raise ValidationError("raw must be a non-empty tuple of finite numbers")
        if not isinstance(self.meta, SampleMeta):
            raise ValidationError("meta must be SampleMeta")
        if self.unit is not None and (not isinstance(self.unit, str) or not self.unit):
            raise ValidationError("unit must be a non-empty string or None")


@dataclass(frozen=True, slots=True)
class AngleSample(_RawVectorSample):
    """Feedback angles with only explicitly requested derived representations."""

    percent: tuple[float, ...] | None = None
    rad: tuple[float, ...] | None = None

    @property
    def device_raw(self) -> tuple[RawNumber, ...]:
        """Original device counts before L30 wrist feedback tolerance."""
        return self._native("raw", self.raw)

    def __post_init__(self) -> None:
        _RawVectorSample.__post_init__(self)
        for name in ("percent", "rad"):
            values = getattr(self, name)
            if values is not None and (
                not isinstance(values, tuple)
                or len(values) != len(self.raw)
                or any(not _is_finite_number(value) for value in values)
            ):
                raise ValidationError(f"{name} must contain one finite value per joint")


@dataclass(frozen=True, slots=True)
class MeasuredSpeedSample(_RawVectorSample):
    """Measured speeds in the device's original units."""


@dataclass(frozen=True, slots=True)
class ConfiguredAngleSample(_RawVectorSample):
    """Configured protocol angle targets."""


@dataclass(frozen=True, slots=True)
class ConfiguredSpeedSample(_RawVectorSample):
    """Configured speed values, distinct from measured speeds."""


@dataclass(frozen=True, slots=True)
class ConfiguredAccelerationSample(_RawVectorSample):
    """Configured acceleration values."""


@dataclass(frozen=True, slots=True)
class CurrentSample(_RawVectorSample):
    """Measured current values."""


@dataclass(frozen=True, slots=True)
class CurrentLimitSample(_RawVectorSample):
    """Configured current limits."""


@dataclass(frozen=True, slots=True)
class PositionKpSample(_RawVectorSample):
    """Configured proportional position gains."""


@dataclass(frozen=True, slots=True)
class PositionKdSample(_RawVectorSample):
    """Configured derivative position gains."""


@dataclass(frozen=True, slots=True)
class TorqueKdSample(_RawVectorSample):
    """Configured derivative torque gains."""


@dataclass(frozen=True, slots=True)
class ConfiguredTorqueSample(_RawVectorSample):
    """Configured protocol torque targets."""


@dataclass(frozen=True, slots=True)
class TorqueSample(_RawVectorSample):
    """Torque-channel values with interpretation defined by capabilities."""


@dataclass(frozen=True, slots=True)
class TorqueLimitSample(_RawVectorSample):
    """Configured torque limits."""


@dataclass(frozen=True, slots=True)
class TemperatureSample(_RawVectorSample):
    """Protocol temperatures and their unit, with optional Fahrenheit values.

    ``unit`` describes ``raw``; requesting Fahrenheit never replaces the raw
    Celsius values. An unknown protocol unit is not assumed to be Celsius.
    """

    unit: str | None = None
    fahrenheit: tuple[float, ...] | None = None

    def __post_init__(self) -> None:
        _RawVectorSample.__post_init__(self)
        if self.fahrenheit is not None and (
            self.unit != "degree_celsius"
            or not isinstance(self.fahrenheit, tuple)
            or len(self.fahrenheit) != len(self.raw)
            or any(not _is_finite_number(value) for value in self.fahrenheit)
        ):
            raise ValidationError(
                "fahrenheit requires Celsius raw and one finite value per temperature"
            )


@dataclass(frozen=True, slots=True)
class VoltageSample(_RawVectorSample):
    """Device voltage values."""


@dataclass(frozen=True, slots=True)
class VoltageLimitSample(_RawVectorSample):
    """Configured voltage limits in the device's original units."""


@dataclass(frozen=True, slots=True)
class TemperatureLimitSample(_RawVectorSample):
    """Configured temperature limits without derived representations."""


@dataclass(frozen=True, slots=True)
class MotionTimeSample(_RawVectorSample):
    """Configured motion times."""


@dataclass(frozen=True, slots=True)
class FaultSample(SampleView):
    """Active decoded identifiers per joint; raw fault codes stay private."""

    fault_statuses: tuple[tuple[str, ...], ...]
    meta: SampleMeta

    def __post_init__(self) -> None:
        if not isinstance(self.meta, SampleMeta):
            raise ValidationError("meta must be SampleMeta")
        if not isinstance(self.fault_statuses, tuple) or not self.fault_statuses:
            raise ValidationError("fault_statuses must contain ordered joint states")
        for codes in self.fault_statuses:
            if (
                not isinstance(codes, tuple)
                or any(not isinstance(code, str) for code in codes)
                or len(set(codes)) != len(codes)
            ):
                raise ValidationError("joint faults must be a unique tuple")
            for code in codes:
                describe_fault(code)

    @property
    def descriptions(self) -> tuple[tuple[str, ...], ...]:
        """Generate Chinese explanations only when explicitly accessed."""
        return tuple(
            tuple(describe_fault(code) for code in codes)
            for codes in self.fault_statuses
        )


@dataclass(frozen=True, slots=True)
class ForceFieldSample(SampleView):
    """One tactile quantity; static layout is an explicit sensor/matrix view."""

    name: str
    raw: tuple[tuple[TactileValue, ...] | None, ...]
    meta: SampleMeta
    valid_values: tuple[tuple[bool, ...] | None, ...] | None = None
    units: tuple[str | None, ...] = dataclass_field(default=(), kw_only=True)

    def __post_init__(self) -> None:
        validate_force_field(self.name)
        if not isinstance(self.meta, SampleMeta):
            raise ValidationError("meta must be SampleMeta")
        if not isinstance(self.raw, tuple) or not self.raw:
            raise ValidationError("force raw must contain ordered sensor entries")
        if self.units == ():
            object.__setattr__(self, "units", (None,) * len(self.raw))
        if (
            not isinstance(self.units, tuple)
            or len(self.units) != len(self.raw)
            or any(
                unit is not None and (not isinstance(unit, str) or not unit)
                for unit in self.units
            )
        ):
            raise ValidationError("units must contain one unit or None per sensor")
        for values in self.raw:
            if values is None:
                continue
            if not isinstance(values, tuple) or not values:
                raise ValidationError("present force data must contain elements")
            for value in values:
                parts = value if self.name == "xyz" else (value,)
                if (
                    not isinstance(parts, tuple)
                    or (self.name == "xyz" and len(parts) != 3)
                    or any(not _is_finite_number(part) for part in parts)
                ):
                    raise ValidationError("force data must contain finite elements")
        if self.valid_values is not None:
            if not isinstance(self.valid_values, tuple) or len(
                self.valid_values
            ) != len(self.raw):
                raise ValidationError("valid_values must match sensor entries")
            for values, mask in zip(self.raw, self.valid_values, strict=True):
                if values is None:
                    if mask is not None:
                        raise ValidationError(
                            "missing field cannot have a validity mask"
                        )
                elif (
                    not isinstance(mask, tuple)
                    or len(mask) != len(values)
                    or any(type(value) is not bool for value in mask)
                ):
                    raise ValidationError("validity mask must match logical elements")


@dataclass(frozen=True, slots=True)
class ForceSample(SampleView):
    """The selected tactile quantities, without duplicate native payloads."""

    fields: tuple[ForceFieldSample, ...]

    def __post_init__(self) -> None:
        if (
            not isinstance(self.fields, tuple)
            or not self.fields
            or any(not isinstance(value, ForceFieldSample) for value in self.fields)
        ):
            raise ValidationError("force fields must contain available quantities")
        if len({field.name for field in self.fields}) != len(self.fields):
            raise ValidationError("force field names must be unique")

    def field(self, name: str) -> ForceFieldSample | None:
        validate_force_field(name)
        return next((field for field in self.fields if field.name == name), None)

    @property
    def meta(self) -> SampleMeta:
        """Compatibility summary of the last query; use each field's own meta.

        Excluded from default serialization: independently queried fields can
        have different sequence numbers and collection times.
        """
        from ._projections import project_meta

        source = getattr(self, "_source", None)
        if source is None:
            return self.fields[-1].meta
        for field in self.fields:
            native = getattr(field, "_source", None)
            if native is not None and native.meta == source.meta:
                return field.meta
        return project_meta(source.meta)

    @property
    def requested_fields(self) -> tuple[str, ...]:
        """Selected names, derived without retaining a second list."""
        return tuple(field.name for field in self.fields)

    def status(self, name: str) -> str:
        """Explicit diagnostic status; API discovery lists supported quantities."""
        validate_force_field(name)
        if self.field(name) is not None:
            return "available"
        source = getattr(self, "_source", None)
        return source.status(name) if source is not None else "not_read"

    @property
    def tactile(self) -> tuple[TactileMatrix, ...]:
        """Explicit compatibility view of matrices; does not perform device I/O."""
        matrices = self._native("tactile", ())
        if matrices:
            return matrices
        # L20 used to cache matrices. Preserve that explicit legacy view after
        # moving its canonical values into Fn/FnS, without changing HOP views.
        capabilities = getattr(self, "_capabilities", None)
        if capabilities is None or capabilities.model != "L20":
            return ()
        result = []
        for sensor in self.sensors:
            metadata = sensor.metadata
            values = cast(
                tuple[RawNumber, ...],
                tuple(
                    value
                    for field in sensor.fields
                    if field.semantic.lower() == "fn"
                    for value in field.values
                ),
            )
            rows, columns = metadata.requested_rows, metadata.requested_columns
            if rows and columns and len(values) == rows * columns:
                result.append(
                    TactileMatrix(
                        metadata.sensor_name,
                        rows,
                        columns,
                        tuple(
                            values[i : i + columns]
                            for i in range(0, len(values), columns)
                        ),
                    )
                )
        return tuple(result)

    @property
    def sensors(self) -> tuple[TactileSensorSample, ...]:
        """Explicit native diagnostic view, including original sensor bytes."""
        return self._native("sensors", ())

    @property
    def raw(self) -> tuple[RawNumber, ...]:
        """Explicit legacy scalar view; use fields for general tactile data."""
        return self._native("raw", ())

    @property
    def fn(self):
        return self.field("fn")

    @property
    def fns(self):
        return self.field("fns")

    @property
    def ft(self):
        return self.field("ft")

    @property
    def fts(self):
        return self.field("fts")

    @property
    def fd(self):
        return self.field("fd")

    @property
    def fds(self):
        return self.field("fds")

    @property
    def px(self):
        return self.field("px")

    @property
    def xyz(self):
        return self.field("xyz")

    @property
    def x(self):
        return self.field("x")

    @property
    def y(self):
        return self.field("y")

    @property
    def z(self):
        return self.field("z")

    @property
    def xs(self):
        return self.field("xs")

    @property
    def ys(self):
        return self.field("ys")

    @property
    def zs(self):
        return self.field("zs")

    @property
    def t(self):
        return self.field("t")


@dataclass(frozen=True, slots=True)
class NormalForceResultantSample(_RawVectorSample):
    """An explicitly requested five-finger FnS view of an existing sample."""

    units: tuple[str | None, ...] = dataclass_field(default=(), kw_only=True)

    def __post_init__(self) -> None:
        _RawVectorSample.__post_init__(self)
        if not self.units:
            object.__setattr__(self, "units", (None,) * len(self.raw))
        if (
            not isinstance(self.units, tuple)
            or len(self.units) != len(self.raw)
            or any(
                unit is not None and (not isinstance(unit, str) or not unit)
                for unit in self.units
            )
        ):
            raise ValidationError("units must contain one unit or None per sensor")

    @classmethod
    def from_force_sample(cls, sample: ForceSample) -> NormalForceResultantSample:
        """Extract existing values without issuing another device request."""
        if not isinstance(sample, ForceSample):
            raise ValidationError("sample must be ForceSample")
        from ._projections import project_sample
        from ._readings import NormalForceResultantSample as NativeResultant

        source = getattr(sample, "_source", None)
        if source is None:
            from .errors import UnsupportedOperationError

            raise UnsupportedOperationError("force sample has no native FnS view")
        return project_sample(NativeResultant.from_force_sample(source), None)

    @property
    def sensor_names(self) -> tuple[str, ...]:
        return self._native("sensor_names", ())


__all__ = [
    "AngleSample",
    "ConfiguredAccelerationSample",
    "ConfiguredAngleSample",
    "ConfiguredSpeedSample",
    "ConfiguredTorqueSample",
    "CurrentLimitSample",
    "CurrentSample",
    "FaultSample",
    "ForceFieldSample",
    "ForceSample",
    "MeasuredSpeedSample",
    "MotionTimeSample",
    "NormalForceResultantSample",
    "PositionKdSample",
    "PositionKpSample",
    "RawNumber",
    "SampleMeta",
    "TactileFieldDescriptor",
    "TactileFieldSample",
    "TactileMatrix",
    "TactileSensorMetadata",
    "TactileSensorSample",
    "TactileValue",
    "TemperatureLimitSample",
    "TemperatureSample",
    "TorqueKdSample",
    "TorqueLimitSample",
    "TorqueSample",
    "VoltageLimitSample",
    "VoltageSample",
]
