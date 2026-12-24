"""Low-frequency tactile information, independent of live pressure values."""

from __future__ import annotations

from dataclasses import dataclass
from dataclasses import field as dataclass_field
from typing import TYPE_CHECKING

from ._force_names import FORCE_FIELDS, _force_field_unit
from .enums import SampleProjection
from .errors import ValidationError

if TYPE_CHECKING:
    from ..capabilities.types import DeviceCapabilities
    from ._readings import TactileSensorMetadata


@dataclass(frozen=True, slots=True)
class SensorInfo:
    """Static sensor type, touchpoint occupancy and supported field names.

    ``None`` means unknown. Layout ones describe physical touchpoints, even
    when a live value is zero, offline or invalid. Values remain packed in
    row-major touchpoint order; no padding is inserted into ``get_force()``.
    """

    sensor_type: str | None
    layout: tuple[tuple[int, ...], ...] | None
    fields: tuple[str, ...]
    units: tuple[str | None, ...] = dataclass_field(default=(), kw_only=True)

    def __post_init__(self) -> None:
        if self.units == ():
            object.__setattr__(self, "units", (None,) * len(self.fields))
        if (
            not isinstance(self.units, tuple)
            or len(self.units) != len(self.fields)
            or any(
                unit is not None and (not isinstance(unit, str) or not unit)
                for unit in self.units
            )
        ):
            raise ValidationError("units must match sensor fields in order")


_YUANCHU_19 = tuple(
    tuple(int(value) for value in row)
    for row in ("0010100", "0101010", "0010100", "1110111", "1110111")
)


def sensor_layout(
    sensor: TactileSensorMetadata, *, model: str | None = None
) -> tuple[tuple[int, ...], ...] | None:
    """Use verified geometry only; a point count alone cannot establish shape."""
    counts = {
        semantic: sum(
            field.element_count
            for field in sensor.field_descriptors
            if field.semantic.lower() == semantic
        )
        for semantic in ("fn", "ft", "fd", "px", "xyz", "x", "y", "z")
    }
    point_counts = {count for count in counts.values() if count}
    if sensor.sensor_type == "TSSP_YC" and point_counts - {1} == {19}:
        return _YUANCHU_19
    rows, columns = sensor.requested_rows, sensor.requested_columns
    # O6 HWK full-pad reads have verified geometry even when rectangle_fill is
    # false. Keep this model-specific rule here so all consumers share it.
    full_pad = (
        model == "O6"
        and sensor.sensor_type == "TSSP_HWK"
        and rows == sensor.maximum_rows
        and columns == sensor.maximum_columns
        and counts["fn"] == rows * columns
    )
    # Some descriptors mix a point array with one sensor-wide proximity value.
    # That scalar does not invalidate the explicitly reported rectangular grid.
    if (
        rows
        and columns
        and (sensor.rectangle_fill or full_pad)
        and rows * columns in point_counts
        and point_counts <= {1, rows * columns}
    ):
        return tuple((1,) * columns for _ in range(rows))
    return None


def sensor_info_from_profile(profile: DeviceCapabilities) -> dict[str, SensorInfo]:
    """Project cached descriptors or the existing fixed classic protocol layout."""
    if profile.tactile_sensors:
        result = {}
        for sensor in profile.tactile_sensors:
            names = tuple(
                dict.fromkeys(
                    field.semantic.lower()
                    for field in sensor.field_descriptors
                    if field.semantic.lower() in FORCE_FIELDS
                )
            )
            result[sensor.sensor_name] = SensorInfo(
                sensor_type=None
                if sensor.sensor_type == "UNKNOWN"
                else sensor.sensor_type,
                layout=sensor_layout(sensor, model=profile.model),
                fields=names,
                units=tuple(
                    _force_field_unit(name, sensor.data_unit) for name in names
                ),
            )
        return result
    result: dict[str, SensorInfo] = {}
    for field in profile.force_fields:
        if field.supported is not True or field.query_channel is None:
            continue
        telemetry = profile.telemetry_channel(field.query_channel)
        assert telemetry is not None
        layout = None
        if (
            telemetry.payload_projection is SampleProjection.TACTILE_MATRIX
            and len(telemetry.shape) == 3
        ):
            rows, columns = telemetry.shape[-2:]
            layout = tuple((1,) * columns for _ in range(rows))
        for index, name in enumerate(field.sensor_names):
            if telemetry.max_matrix_cells is not None:
                layout = None
                if telemetry.matrix_shapes:
                    rows, columns = telemetry.matrix_shapes[index]
                    layout = tuple((1,) * columns for _ in range(rows))
            previous = result.get(name)
            result[name] = SensorInfo(
                sensor_type=None,
                layout=layout
                if layout is not None
                else previous.layout
                if previous
                else None,
                fields=(*previous.fields, field.name) if previous else (field.name,),
                units=(*previous.units, telemetry.raw_unit)
                if previous
                else (telemetry.raw_unit,),
            )
    return result
