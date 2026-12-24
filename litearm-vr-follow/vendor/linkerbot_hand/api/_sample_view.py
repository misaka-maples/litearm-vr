"""Shared serialization and explicit access to retained native evidence."""

from __future__ import annotations

from dataclasses import fields, is_dataclass
from enum import Enum
from functools import lru_cache
from typing import Any, cast


class SampleView:
    """Keep native evidence outside the dataclass's default business fields."""

    __slots__ = ("_capabilities", "_joints_view", "_source")

    def to_dict(self) -> dict[str, object]:
        """Serialize only requested business fields; omit unavailable values."""
        return {
            field.name: _plain(value)
            for field in fields(cast(Any, self))
            if (value := getattr(self, field.name)) is not None
        }

    def _native(self, name: str, default=None):
        source = getattr(self, "_source", None)
        return default if source is None else getattr(source, name, default)


def bind_view(view, source, *, capabilities=None):
    """Bind one immutable view to existing evidence without copying its data."""
    object.__setattr__(view, "_source", source)
    object.__setattr__(view, "_joints_view", None)
    object.__setattr__(view, "_capabilities", capabilities)
    return view


def _plain(value):
    if isinstance(value, Enum):
        return value.value
    if isinstance(value, SampleView):
        return value.to_dict()
    if is_dataclass(value):
        return {
            field.name: _plain(item)
            for field in fields(value)
            if (item := getattr(value, field.name)) is not None
        }
    if isinstance(value, (tuple, list)):
        return [_plain(item) for item in value]
    return value


@lru_cache(maxsize=32)
def _defaults(cls):
    return tuple((field.name, field.default) for field in fields(cls))


def validated_view(cls, source, *, capabilities=None, **values):
    """Construct only from immutable, already validated protocol/cache values.

    Private to the projection boundary: public constructors and dataclasses.replace
    continue to validate arbitrary user data. Do not pass unvalidated inputs here.
    """
    result = object.__new__(cls)
    for name, default in _defaults(cls):
        object.__setattr__(result, name, values.get(name, default))
    return bind_view(result, source, capabilities=capabilities)
