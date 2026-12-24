"""Canonical public tactile selectors, shared without protocol dependencies."""

from typing import Literal, TypeAlias

from .errors import ValidationError

ForceField: TypeAlias = Literal[
    "fn",
    "fns",
    "ft",
    "fts",
    "fd",
    "fds",
    "px",
    "xyz",
    "xs",
    "ys",
    "zs",
    "t",
    "x",
    "y",
    "z",
]
FORCE_FIELDS: tuple[ForceField, ...] = (
    "fn",
    "fns",
    "ft",
    "fts",
    "fd",
    "fds",
    "px",
    "xyz",
    "xs",
    "ys",
    "zs",
    "t",
    "x",
    "y",
    "z",
)
DEFAULT_FORCE_FIELDS: tuple[ForceField, ...] = ("fn", "fns")


def _force_field_unit(name: str, data_unit: str | None) -> str | None:
    """Share existing descriptor units without inventing direction/proximity units."""
    if name == "t":
        return "degC"
    return (
        data_unit
        if name in {"fn", "fns", "ft", "fts", "xyz", "xs", "ys", "zs", "x", "y", "z"}
        else None
    )


def validate_force_field(name: str) -> None:
    if not isinstance(name, str) or name not in FORCE_FIELDS:
        raise ValidationError(
            "force fields must be lowercase " + ", ".join(FORCE_FIELDS) + "; "
            "pass the timeout as timeout=..."
        )
