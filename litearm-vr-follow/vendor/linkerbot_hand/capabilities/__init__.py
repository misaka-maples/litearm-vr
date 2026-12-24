"""Internal device rules; ordinary SDK use does not inspect a capability tree."""

from .registry import SUPPORTED_MODELS
from .values import CommandSemantic, TelemetrySemantic

__all__ = ["SUPPORTED_MODELS", "CommandSemantic", "TelemetrySemantic"]
