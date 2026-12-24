"""Immutable aggregation of already acquired tactile quantities (no I/O)."""

from __future__ import annotations

from dataclasses import replace

from ._force_names import FORCE_FIELDS
from ._readings import ForceSample
from .errors import DeviceNotReadyError


def merge_force_samples(
    previous: ForceSample | None, current: ForceSample
) -> ForceSample:
    """Merge complete queries, retaining each field's original metadata."""
    if previous is None:
        return current
    if previous.meta.connection_generation != current.meta.connection_generation:
        raise DeviceNotReadyError("force queries crossed a connection generation")
    if (
        previous.unsupported_fields == current.unsupported_fields
        and all(
            field.query_channel == current.query_channel for field in previous.fields
        )
        and (current.tactile or not previous.tactile)
        and (current.sensors or not previous.sensors)
    ):
        return current
    # A shared read replaces every quantity that could belong to that query.
    fields = {
        field.name: field
        for field in previous.fields
        if field.query_channel != current.query_channel
    }
    fields.update((field.name, field) for field in current.fields)
    unsupported = set(previous.unsupported_fields) | set(current.unsupported_fields)
    unsupported.difference_update(fields)
    unsupported_fields = tuple(name for name in FORCE_FIELDS if name in unsupported)
    return replace(
        current,
        # Preserve the original matrix/descriptor view in snapshots that also
        # receive independent scalar queries. Named fields carry scalar data.
        raw=previous.raw
        if (previous.tactile or previous.sensors)
        and not (current.tactile or current.sensors)
        else current.raw,
        tactile=current.tactile or previous.tactile,
        sensors=current.sensors or previous.sensors,
        fields=tuple(fields[name] for name in FORCE_FIELDS if name in fields),
        unsupported_fields=unsupported_fields,
    )
