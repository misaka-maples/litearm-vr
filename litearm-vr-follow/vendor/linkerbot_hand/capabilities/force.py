"""Map public tactile quantities to physical queries without model switches."""

from __future__ import annotations

from dataclasses import dataclass
from typing import TYPE_CHECKING

from ..api._force_names import DEFAULT_FORCE_FIELDS, FORCE_FIELDS
from ..api.enums import SampleProjection
from .values import TelemetrySemantic

if TYPE_CHECKING:
    from .types import DeviceCapabilities

FORCE_QUERIES = frozenset(
    (
        TelemetrySemantic.FORCE,
        TelemetrySemantic.FORCE_FNS,
        TelemetrySemantic.FORCE_FT,
        TelemetrySemantic.FORCE_FTS,
        TelemetrySemantic.FORCE_FD,
        TelemetrySemantic.FORCE_FDS,
        TelemetrySemantic.FORCE_PX,
    )
)


def default_force_fields(capabilities: DeviceCapabilities) -> tuple[str, ...]:
    """Auto-read descriptor streams; preserve independent legacy query defaults."""
    if any(
        telemetry.semantic in FORCE_QUERIES
        and telemetry.payload_projection is SampleProjection.TACTILE_DESCRIPTOR
        for telemetry in capabilities.telemetry
    ):
        return FORCE_FIELDS
    return DEFAULT_FORCE_FIELDS


@dataclass(frozen=True, slots=True)
class ForceFieldCapability:
    """One lowercase field; ``supported=None`` awaits sensor descriptors.

    ``query_channel`` identifies the shared physical transaction for scheduling
    and metrics. Equal channels mean one read, even with different field rates.
    Sensor layouts own descriptor units/encodings; telemetry owns query metadata.
    Shared queries and firmware rejection are derived from their existing sources,
    rather than copied into every field capability.
    """

    name: str
    supported: bool | None
    query_channel: TelemetrySemantic | None
    sensor_names: tuple[str, ...] = ()


def force_field_capabilities(
    capabilities: DeviceCapabilities,
) -> tuple[ForceFieldCapability, ...]:
    result: dict[str, ForceFieldCapability] = {
        name: ForceFieldCapability(name, False, None) for name in FORCE_FIELDS
    }
    for telemetry in capabilities.telemetry:
        if telemetry.semantic not in FORCE_QUERIES:
            continue
        descriptor = telemetry.payload_projection is SampleProjection.TACTILE_DESCRIPTOR
        names = telemetry.force_fields
        if descriptor:
            names = names or FORCE_FIELDS
        elif (
            not names
            and telemetry.payload_projection is SampleProjection.TACTILE_MATRIX
        ):
            names = ("fn",)
        disabled = telemetry.semantic in capabilities.firmware_unsupported_telemetry
        for name in names:
            sensors = telemetry.channels
            supported: bool | None = True
            if descriptor:
                if capabilities.tactile_sensors:
                    sensors = tuple(
                        sensor.sensor_name
                        for sensor in capabilities.tactile_sensors
                        if sensor.available
                        and any(
                            field.semantic.lower() == name
                            for field in sensor.field_descriptors
                        )
                    )
                    supported = bool(sensors)
                else:
                    supported = None
            result[name] = ForceFieldCapability(
                name=name,
                supported=False if disabled else supported,
                query_channel=telemetry.semantic,
                sensor_names=sensors,
            )
    return tuple(result.values())
