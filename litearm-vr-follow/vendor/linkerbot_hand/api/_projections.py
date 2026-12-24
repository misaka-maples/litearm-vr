"""Project validated canonical data into minimal consumer-owned views (no I/O)."""

from __future__ import annotations

from dataclasses import fields
from typing import Any, cast

from . import _readings as cached
from . import readings, stall
from ._sample_view import bind_view, validated_view
from .device_info import DeviceInfo, VersionField
from .enums import ProtocolKind
from .errors import UnsupportedOperationError, ValidationError
from .readings import (
    AngleSample,
    FaultSample,
    ForceFieldSample,
    ForceSample,
    SampleMeta,
    TemperatureSample,
)
from .snapshot import HandSnapshot, JointState
from .time import SampleTimestamp


def validate_formats(formats, capabilities) -> tuple[str, ...]:
    """Check all requested mappings before any active device query."""
    if isinstance(formats, (str, bytes)):
        raise ValidationError("formats must be a sequence, e.g. ('percent',)")
    try:
        selected = tuple(dict.fromkeys(formats))
    except TypeError as error:
        raise ValidationError("formats must contain raw, percent or rad") from error
    if any(name not in {"raw", "percent", "rad"} for name in selected):
        raise ValidationError("formats must contain raw, percent or rad")
    for name, attribute in (
        ("percent", "percent_mapping"),
        ("rad", "physical_angle_mapping"),
    ):
        if name not in selected:
            continue
        missing = [
            joint.name
            for joint in capabilities.joints
            if getattr(joint, attribute) is None
        ]
        if missing:
            if len(missing) == len(capabilities.joints):
                converter = "calibrated radians" if name == "rad" else "percent"
                message = f"{capabilities.model} {name} mapping unavailable: no {converter} converter is configured"
            else:
                message = f"{name} mapping unavailable for joints: {', '.join(missing)}"
            raise UnsupportedOperationError(
                message,
                operation="get_angles",
                model=capabilities.model,
            )
    return selected


def project_meta(meta: cached.SampleMeta) -> SampleMeta:
    ns = meta.collected_at_ns
    if ns is None:
        raise ValidationError("cannot expose an unavailable sample")
    return SampleMeta(meta.sequence, SampleTimestamp.from_nanoseconds(ns))


def project_angles(sample, capabilities, formats=()) -> AngleSample:
    selected = validate_formats(formats, capabilities)
    return project_validated_angles(sample, capabilities, selected)


def _feedback_angles(raw, capabilities):
    """Bound small L30 wrist overruns without changing the cached evidence."""
    if capabilities.protocol is not ProtocolKind.L30_Z:
        return raw
    # V6 reports the wrist last. Tolerance is 10% of each endpoint, not
    # 10% of the full span. Larger excursions must still fail write validation.
    bounds = capabilities.joints[-1].raw_angle_range
    wrist = raw[-1]
    if bounds.maximum < wrist <= bounds.maximum + abs(bounds.maximum) // 10:
        return (*raw[:-1], bounds.maximum)
    if bounds.minimum - abs(bounds.minimum) // 10 <= wrist < bounds.minimum:
        return (*raw[:-1], bounds.minimum)
    return raw


def project_validated_angles(sample, capabilities, selected=()) -> AngleSample:
    """Project cache values after format/mapping validation at the caller."""
    from ..capabilities.types import TelemetrySemantic
    from ..conversion.percent import (
        _raw_angles_to_percent,
        _raw_angles_to_physical_rad,
    )

    channel = capabilities.telemetry_channel(TelemetrySemantic.ANGLES)
    raw = _feedback_angles(sample.raw, capabilities)

    values: dict[str, Any] = {
        "raw": raw,
        "meta": project_meta(sample.meta),
        "unit": channel.raw_unit if channel else None,
        "percent": cast(tuple[float, ...], _raw_angles_to_percent(raw, capabilities))
        if "percent" in selected
        else None,
        "rad": cast(tuple[float, ...], _raw_angles_to_physical_rad(raw, capabilities))
        if "rad" in selected
        else None,
    }
    # Derived arithmetic can overflow even when the protocol values are finite.
    for name in ("percent", "rad"):
        converted = values[name]
        if converted is not None and any(
            not cached._is_finite_number(value) for value in converted
        ):
            raise ValidationError(f"{name} must contain one finite value per joint")
    return validated_view(AngleSample, sample, **values)


def project_faults(sample: cached.FaultSample) -> FaultSample:
    statuses = (
        tuple(status.codes for status in sample.statuses)
        if sample.statuses
        else tuple(("unknown_status",) for _ in sample.raw)
    )
    return validated_view(
        FaultSample, sample, fault_statuses=statuses, meta=project_meta(sample.meta)
    )


def validate_temperature_formats(formats, capabilities) -> tuple[str, ...]:
    """Validate temperature formats before any device I/O."""
    from ..capabilities.types import TelemetrySemantic

    message = "temperature formats must contain raw or fahrenheit"
    if isinstance(formats, (str, bytes)):
        raise ValidationError(message)
    try:
        selected = tuple(dict.fromkeys(formats))
    except TypeError as error:
        raise ValidationError(message) from error
    if any(name not in {"raw", "fahrenheit"} for name in selected):
        raise ValidationError(message)
    channel = capabilities.telemetry_channel(TelemetrySemantic.TEMPERATURES)
    if "fahrenheit" in selected and (
        channel is None or channel.raw_unit != "degree_celsius"
    ):
        raise UnsupportedOperationError(
            "Fahrenheit conversion requires a known Celsius temperature unit",
            operation="get_temperatures",
            model=capabilities.model,
        )
    return selected


def project_validated_temperatures(
    sample, capabilities, selected=()
) -> TemperatureSample:
    """Add units and requested conversions without mutating the canonical cache."""
    from ..capabilities.types import TelemetrySemantic

    channel = capabilities.telemetry_channel(TelemetrySemantic.TEMPERATURES)
    fahrenheit = (
        tuple(value * 1.8 + 32.0 for value in sample.raw)
        if "fahrenheit" in selected
        else None
    )
    if fahrenheit is not None and any(
        not cached._is_finite_number(value) for value in fahrenheit
    ):
        raise ValidationError("fahrenheit must contain finite values")
    return validated_view(
        TemperatureSample,
        sample,
        raw=sample.raw,
        meta=project_meta(sample.meta),
        unit=channel.raw_unit if channel else None,
        fahrenheit=fahrenheit,
    )


def project_force(
    sample: cached.ForceSample, selected=None, *, capabilities=None
) -> ForceSample | None:
    quantities = []
    metadata = {}
    for field in sample.fields:
        if not field.meta.valid or (
            selected is not None and field.name not in selected
        ):
            continue
        # All-valid masks carry no additional information; missing fields stay None.
        mask = (
            field.valid_values
            if field.valid_values is not None
            and any(
                values is not None and not all(values) for values in field.valid_values
            )
            else None
        )
        key = (field.query_channel, field.meta.sequence)
        if key not in metadata:
            metadata[key] = project_meta(field.meta)
        quantities.append(
            validated_view(
                ForceFieldSample,
                field,
                name=field.name,
                raw=field.raw,
                meta=metadata[key],
                valid_values=mask,
                units=field.units,
            )
        )
    if not quantities:
        return None
    return validated_view(
        ForceSample, sample, capabilities=capabilities, fields=tuple(quantities)
    )


def project_sample(sample, capabilities, *, formats=(), semantic=None):
    if not sample.meta.valid:
        return None
    if (
        isinstance(sample, cached._RawVectorSample)
        and not isinstance(sample, cached.FaultSample)
        and sample.sample_name == "AngleSample"
    ):
        return (
            project_angles(sample, capabilities, formats)
            if formats
            else project_validated_angles(sample, capabilities)
        )
    if isinstance(sample, cached.FaultSample):
        return project_faults(sample)
    if isinstance(sample, cached.ForceSample):
        return project_force(sample, capabilities=capabilities)
    if (
        isinstance(sample, cached._RawVectorSample)
        and sample.sample_name == "TemperatureSample"
    ):
        selected = (
            validate_temperature_formats(formats, capabilities) if formats else ()
        )
        return project_validated_temperatures(sample, capabilities, selected)
    if isinstance(sample, cached.NormalForceResultantSample):
        return validated_view(
            readings.NormalForceResultantSample,
            sample,
            raw=sample.raw,
            meta=project_meta(sample.meta),
            units=sample.units,
        )
    sample_type = getattr(readings, sample.sample_name, None) or getattr(
        stall, sample.sample_name
    )
    channel = capabilities.telemetry_channel(semantic) if semantic is not None else None
    return validated_view(
        sample_type,
        sample,
        raw=sample.raw,
        meta=project_meta(sample.meta),
        unit=channel.raw_unit if channel else None,
    )


def project_version(source) -> VersionField | None:
    return (
        None
        if source is None or source.text.startswith("raw:")
        else bind_view(VersionField(source.text), source)
    )


def project_device_info(source) -> DeviceInfo:
    values: dict[str, Any] = {}
    for field in fields(DeviceInfo):
        value = getattr(source, field.name)
        if field.name == "meta":
            value = project_meta(value)
        elif (
            field.name.endswith("_version")
            and field.name != "protocol_version"
            and value is not None
        ):
            value = project_version(value)
        values[field.name] = value
    return bind_view(DeviceInfo(**values), source)


def project_snapshot(source, capabilities, *, previous=None) -> HandSnapshot:
    from ..capabilities.types import TelemetrySemantic

    values = {}
    prior_source = getattr(previous, "_source", None)
    for field in fields(HandSnapshot):
        name = "faults" if field.name == "fault_statuses" else field.name
        sample = getattr(source, name)
        if prior_source is not None and sample is getattr(prior_source, name):
            values[field.name] = getattr(previous, field.name)
        else:
            values[field.name] = (
                None
                if sample is None
                else project_sample(
                    sample, capabilities, semantic=TelemetrySemantic(name)
                )
            )
    return validated_view(HandSnapshot, source, capabilities=capabilities, **values)


def project_joints(snapshot: HandSnapshot) -> tuple[JointState, ...]:
    from ..conversion.percent import raw_angles_to_percent, raw_angles_to_physical_rad

    previous = getattr(snapshot, "_joints_view", None)
    if previous is not None:
        return previous
    capabilities = getattr(snapshot, "_capabilities", None)
    if capabilities is None:
        return ()
    angles = snapshot.angles
    percent = () if angles is None else raw_angles_to_percent(angles.raw, capabilities)
    rad = () if angles is None else raw_angles_to_physical_rad(angles.raw, capabilities)
    channels = {
        "angle_raw": snapshot.angles,
        "measured_speed_raw": snapshot.measured_speeds,
        "configured_speed_raw": snapshot.configured_speeds,
        "current_raw": snapshot.currents,
        "current_limit_raw": snapshot.current_limits,
        "torque_limit_raw": snapshot.torques_limits,
        "torque_raw": snapshot.torques,
        "temperature_raw": snapshot.temperatures,
    }
    result = tuple(
        JointState(
            index=joint.index,
            name=joint.name,
            **{
                name: None
                if sample is None or index >= len(sample.raw)
                else sample.raw[index]
                for name, sample in channels.items()
            },
            angle_percent=None if not percent else percent[index],
            rad=None if not rad else rad[index],
            fault_statuses=None
            if snapshot.fault_statuses is None
            else snapshot.fault_statuses.fault_statuses[index],
        )
        for index, joint in enumerate(capabilities.joints)
    )
    object.__setattr__(snapshot, "_joints_view", result)
    return result
