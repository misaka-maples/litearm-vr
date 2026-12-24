"""Resolve user rates to deduplicated physical queries for every caller."""

from __future__ import annotations

from ..api._force_names import FORCE_FIELDS
from ..api.config import PollingPlan
from ..api.errors import UnsupportedFirmwareError, UnsupportedOperationError
from .force import default_force_fields
from .types import DeviceCapabilities, TelemetrySemantic

POLL_CHANNELS = {
    "angles": TelemetrySemantic.ANGLES,
    "speeds": TelemetrySemantic.MEASURED_SPEEDS,
    "force": TelemetrySemantic.FORCE,
    "temperature": TelemetrySemantic.TEMPERATURES,
    "current": TelemetrySemantic.CURRENTS,
    "faults": TelemetrySemantic.FAULTS,
    "torques": TelemetrySemantic.TORQUES,
    "voltage": TelemetrySemantic.VOLTAGES,
}


def requested_force_rates(
    plan: PollingPlan, capabilities: DeviceCapabilities
) -> dict[str, float]:
    """Combine automatic available fields with explicit per-field intent."""
    defaults = default_force_fields(capabilities)
    fields = {field.name: field for field in capabilities.force_fields}
    return {
        name: max(
            plan.force_hz
            if name in defaults and fields[name].supported is not False
            else 0.0,
            getattr(plan, f"force_{name}_hz"),
        )
        for name in FORCE_FIELDS
    }


def resolve_poll_rates(
    plan: PollingPlan,
    capabilities: DeviceCapabilities,
    *,
    strict: bool = True,
) -> dict[TelemetrySemantic, float]:
    """Validate support and combine shared query rates with max, never sum."""
    result: dict[TelemetrySemantic, float] = {}
    for channel, rate in plan.enabled_rates():
        if channel == "force" or channel.startswith("force_"):
            continue
        semantic = POLL_CHANNELS[channel]
        telemetry = capabilities.telemetry_channel(semantic)
        if semantic in capabilities.firmware_unsupported_telemetry:
            if not strict:
                continue
            raise UnsupportedFirmwareError(
                f"{capabilities.model} firmware does not support polling {channel}"
            )
        if telemetry is None or not telemetry.device_queried:
            raise UnsupportedOperationError(
                f"{capabilities.model} cannot poll {channel}"
            )
        result[semantic] = rate
    fields = {field.name: field for field in capabilities.force_fields}
    defaults = default_force_fields(capabilities)
    for name, rate in requested_force_rates(plan, capabilities).items():
        if rate <= 0:
            continue
        field = fields[name]
        if field.supported is False:
            if not strict:
                continue
            error_type = (
                UnsupportedFirmwareError
                if field.query_channel in capabilities.firmware_unsupported_telemetry
                else UnsupportedOperationError
            )
            raise error_type(f"{capabilities.model} cannot poll force_{name}")
        if field.query_channel is not None:
            result[field.query_channel] = max(result.get(field.query_channel, 0), rate)
    if (
        strict
        and plan.force_hz > 0
        and not any(fields[name].supported is not False for name in defaults)
    ):
        error_type = (
            UnsupportedFirmwareError
            if any(
                fields[name].query_channel
                in capabilities.firmware_unsupported_telemetry
                for name in defaults
            )
            else UnsupportedOperationError
        )
        raise error_type(f"{capabilities.model} cannot poll force")
    return result
