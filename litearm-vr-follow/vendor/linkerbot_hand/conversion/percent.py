"""Strict percent/raw angle conversion driven only by capabilities."""

from __future__ import annotations

from collections.abc import Iterable
from typing import TYPE_CHECKING

from ..api._readings import RawNumber
from ..api.errors import UnsupportedOperationError, ValidationError
from ..capabilities.ranges import is_finite_number
from ..capabilities.types import DeviceCapabilities
from ..capabilities.values import CommandSemantic
from .values import percent_to_raw_values, validate_command_values

if TYPE_CHECKING:
    from ..api.device import HandDevice


def percent_to_raw_angles(
    values: Iterable[RawNumber],
    capabilities: DeviceCapabilities | HandDevice,
) -> tuple[RawNumber, ...]:
    """Convert strict ``0..100`` joint values to exact protocol values.

    Args:
        values: One finite percent value per joint in capability order.
        capabilities: HandDevice; the internal profile is resolved without I/O.

    Returns:
        Quantized protocol values in capability order.

    Raises:
        ValidationError: If values have invalid count, type, or range.
        UnsupportedOperationError: If any joint lacks a percent mapping.
    """

    capabilities = _device_profile(capabilities)

    command = capabilities.command(CommandSemantic.ANGLES)
    if command is None:
        raise UnsupportedOperationError(
            "angles are not writable",
            operation="set_percent_angles",
            model=capabilities.model,
        )
    return percent_to_raw_values(
        values,
        command,
        operation="set_percent_angles",
        model=capabilities.model,
        label="percent angles",
    )


def validate_raw_angles(
    values: Iterable[RawNumber],
    capabilities: DeviceCapabilities | HandDevice,
) -> tuple[RawNumber, ...]:
    """Validate exact protocol angle values without conversion or clamping."""

    capabilities = _device_profile(capabilities)

    command = capabilities.command(CommandSemantic.ANGLES)
    if command is None:
        raise UnsupportedOperationError(
            "angles are not writable",
            operation="set_angles",
            model=capabilities.model,
        )
    return validate_command_values(values, command, label="raw angles")


def raw_angles_to_percent(
    values: Iterable[RawNumber],
    capabilities: DeviceCapabilities | HandDevice,
) -> tuple[float | None, ...]:
    """Map device feedback to percent without rejecting or clamping evidence."""

    capabilities = _device_profile(capabilities)

    return _raw_angles_to_percent(
        _coerce_values(values, len(capabilities.joints), "raw angles"), capabilities
    )


def _raw_angles_to_percent(raw, capabilities) -> tuple[float | None, ...]:
    """Convert a validated cache tuple; public callers validate above."""
    result: list[float | None] = []
    for joint, value in zip(capabilities.joints, raw, strict=True):
        mapping = joint.percent_mapping
        if mapping is None:
            result.append(None)
            continue
        result.append(
            100
            * (value - mapping.raw_at_zero)
            / (mapping.raw_at_hundred - mapping.raw_at_zero)
        )
    return tuple(result)


def raw_angles_to_physical_rad(
    values: Iterable[RawNumber],
    capabilities: DeviceCapabilities | HandDevice,
) -> tuple[float | None, ...]:
    """Map feedback only where a profile provides calibrated radians."""

    capabilities = _device_profile(capabilities)

    return _raw_angles_to_physical_rad(
        _coerce_values(values, len(capabilities.joints), "raw angles"), capabilities
    )


def _raw_angles_to_physical_rad(raw, capabilities) -> tuple[float | None, ...]:
    """Convert a validated cache tuple; missing mappings stay unavailable."""
    result: list[float | None] = []
    for joint, value in zip(capabilities.joints, raw, strict=True):
        mapping = joint.physical_angle_mapping
        if mapping is None:
            result.append(None)
            continue
        result.append(
            mapping.radians_at_first
            + (value - mapping.raw_at_first)
            * (mapping.radians_at_second - mapping.radians_at_first)
            / (mapping.raw_at_second - mapping.raw_at_first)
        )
    return tuple(result)


def raw_angles_within_declared_range(
    values: Iterable[RawNumber],
    capabilities: DeviceCapabilities | HandDevice,
) -> bool:
    """Return whether all feedback values fall inside declared raw ranges."""

    capabilities = _device_profile(capabilities)

    raw = _coerce_values(values, len(capabilities.joints), "raw angles")
    return all(
        joint.raw_angle_range.contains(value)
        for joint, value in zip(capabilities.joints, raw, strict=True)
    )


def _coerce_values(
    values: Iterable[RawNumber],
    expected_count: int,
    label: str,
) -> tuple[RawNumber, ...]:
    if isinstance(values, (str, bytes)):
        raise ValidationError(f"{label} must be a numeric iterable")
    try:
        result = tuple(values)
    except TypeError as error:
        raise ValidationError(f"{label} must be iterable", cause=error) from error
    if len(result) != expected_count:
        raise ValidationError(
            f"{label} requires {expected_count} values, got {len(result)}"
        )
    for value in result:
        if not is_finite_number(value):
            raise ValidationError(f"{label} values must be finite numbers")
    return result


__all__ = [
    "percent_to_raw_angles",
    "raw_angles_to_percent",
    "raw_angles_to_physical_rad",
    "raw_angles_within_declared_range",
    "validate_raw_angles",
]


def _device_profile(source: DeviceCapabilities | HandDevice) -> DeviceCapabilities:
    if isinstance(source, DeviceCapabilities):
        return source
    from ..api.device import HandDevice

    if isinstance(source, HandDevice):
        return source._get_profile()
    raise ValidationError("angle conversion requires a HandDevice")
