"""Project tactile values using one bounded descriptor layout per generation."""

from __future__ import annotations

from dataclasses import dataclass

from ..api._force_names import FORCE_FIELDS, _force_field_unit
from ..api._readings import (
    ForceFieldSample,
    ForceSample,
    SampleMeta,
    TactileSensorMetadata,
)
from ..api.enums import ProtocolKind
from ..capabilities.types import DeviceCapabilities
from ..protocols.base import SamplePayload

_DESCRIPTOR_NOTE = (
    "Exact descriptor values, little-endian multibyte encoding; "
    "force units are device-reported sensor units, without conversion. "
    "Direction/proximity units are not inferred from the force unit."
)


@dataclass(frozen=True, slots=True)
class _FieldLayout:
    name: str
    sensor_names: tuple[str, ...]
    indices: tuple[tuple[int, ...], ...]
    units: tuple[str | None, ...]
    encodings: tuple[str | None, ...]
    scale_note: str


def _descriptor_layout(metadata: tuple[TactileSensorMetadata, ...]):
    sensor_names = tuple(sensor.sensor_name for sensor in metadata)
    layout = []
    for name in FORCE_FIELDS:
        indices = tuple(
            tuple(
                index
                for index, field in enumerate(sensor.field_descriptors)
                if field.semantic.lower() == name
            )
            if sensor.available
            else ()
            for sensor in metadata
        )
        if not any(indices):
            continue
        layout.append(
            _FieldLayout(
                name=name,
                sensor_names=sensor_names,
                indices=indices,
                units=tuple(
                    _force_field_unit(name, sensor.data_unit) if group else None
                    for sensor, group in zip(metadata, indices, strict=True)
                ),
                encodings=tuple(
                    ";".join(
                        sensor.field_descriptors[index].data_type for index in group
                    )
                    if group
                    else None
                    for sensor, group in zip(metadata, indices, strict=True)
                ),
                scale_note=_DESCRIPTOR_NOTE
                + (" Temperature T is in degrees Celsius." if name == "t" else ""),
            )
        )
    present = {field.name for field in layout}
    return tuple(layout), tuple(name for name in FORCE_FIELDS if name not in present)


class ForceSampleBuilder:
    """Keep only the current sensor layout, never acquired values or history."""

    def __init__(self) -> None:
        self._metadata: tuple[TactileSensorMetadata, ...] = ()
        self._layout: tuple[_FieldLayout, ...] = ()
        self._unsupported: tuple[str, ...] = ()

    def build(
        self, payload: SamplePayload, meta: SampleMeta, capabilities: DeviceCapabilities
    ) -> ForceSample:
        telemetry = capabilities.telemetry_channel(payload.semantic)
        assert telemetry is not None
        fields = []
        query = payload.semantic.value
        if payload.sensors:
            metadata = tuple(sensor.metadata for sensor in payload.sensors)
            if metadata != self._metadata:
                self._layout, self._unsupported = _descriptor_layout(metadata)
                self._metadata = metadata
            for layout in self._layout:
                values = tuple(
                    None
                    if not group
                    else sensor.fields[group[0]].values
                    if len(group) == 1
                    else tuple(
                        value
                        for index in group
                        for value in sensor.fields[index].values
                    )
                    for sensor, group in zip(
                        payload.sensors, layout.indices, strict=True
                    )
                )
                fields.append(
                    ForceFieldSample(
                        name=layout.name,
                        sensor_names=layout.sensor_names,
                        raw=values,
                        units=layout.units,
                        encodings=layout.encodings,
                        valid_values=None,
                        meta=meta,
                        query_channel=query,
                        scale_note=layout.scale_note,
                    )
                )
            unsupported = self._unsupported
        else:
            names = telemetry.force_fields or (("fn",) if payload.tactile else ())
            values = (
                tuple(
                    tuple(value for row in matrix.raw for value in row)
                    for matrix in payload.tactile
                )
                if payload.tactile
                else tuple((value,) for value in payload.raw)
            )
            units = (telemetry.raw_unit,) * len(values)
            encodings = (telemetry.raw_encoding,) * len(values)
            for name in names:
                masks = None
                legacy_direction = (
                    name == "fds"
                    and capabilities.protocol is not ProtocolKind.MODBUS_RTU
                )
                if (telemetry.valid_raw_range is not None or legacy_direction) and any(
                    not (
                        telemetry.valid_raw_range.contains(value)
                        if telemetry.valid_raw_range is not None
                        else 0 <= value <= 0x7F
                    )
                    for finger in values
                    for value in finger
                ):
                    masks = tuple(
                        tuple(
                            telemetry.valid_raw_range.contains(value)
                            if telemetry.valid_raw_range is not None
                            else 0 <= value <= 0x7F
                            for value in finger
                        )
                        for finger in values
                    )
                fields.append(
                    ForceFieldSample(
                        name=name,
                        sensor_names=telemetry.channels,
                        raw=values,
                        units=units,
                        encodings=encodings,
                        valid_values=masks,
                        meta=meta,
                        query_channel=query,
                        scale_note=telemetry.raw_scale_note,
                    )
                )
            unsupported = tuple(
                field.name
                for field in capabilities.force_fields
                if field.supported is False
            )
        return ForceSample(
            raw=payload.raw,
            tactile=payload.tactile,
            sensors=payload.sensors,
            meta=meta,
            fields=tuple(fields),
            unsupported_fields=unsupported,
            query_channel=query,
        )
