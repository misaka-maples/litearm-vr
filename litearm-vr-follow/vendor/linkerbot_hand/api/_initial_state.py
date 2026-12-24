"""Deterministic zero-I/O state created before the first device open."""

from ..capabilities.types import DeviceCapabilities
from ._snapshot import HandSnapshot
from .commands import CommandFamily
from .enums import DataOrigin
from .health import (
    ChannelMetrics,
    CommandFamilyMetrics,
    ConnectionState,
    DataAge,
    HealthStatus,
    LatencyMetrics,
    LifecycleState,
    TransportMetrics,
)


def make_initial_snapshot(capabilities: DeviceCapabilities) -> HandSnapshot:
    """Channels without a successful acquisition have no stored sample."""
    return HandSnapshot(captured_at=0.0, snapshot_sequence=0, connection_generation=0)


def make_initial_health(capabilities: DeviceCapabilities) -> HealthStatus:
    """Build complete zero counters and per-channel unavailable ages."""

    channels = tuple(
        ChannelMetrics(
            channel=telemetry.semantic.value,
            requested_hz=0.0,
            achieved_hz=0.0,
            missed_deadlines=0,
            timeouts=0,
            completed_reads=0,
            command_feedback_samples=0,
            feedback_samples=0,
            feedback_policy=None,
            data_age=DataAge(
                channel=telemetry.semantic.value,
                age_s=None,
                valid=False,
                stale=True,
                sequence=0,
                connection_generation=0,
                origin=DataOrigin.NONE,
            ),
        )
        for telemetry in capabilities.telemetry
    )
    return HealthStatus(
        lifecycle_state=LifecycleState.CLOSED,
        connection_state=ConnectionState.CLOSED,
        connected=False,
        polling_active=False,
        connection_generation=0,
        identity_verified=False,
        reconnect_count=0,
        last_successful_send_at=None,
        last_successful_receive_at=None,
        last_successful_transaction_at=None,
        consecutive_errors=0,
        recent_error=None,
        command_families=tuple(
            CommandFamilyMetrics(family=family) for family in CommandFamily
        ),
        discrete_queue_depth=0,
        channels=channels,
        transaction_latency=LatencyMetrics(),
        transport=TransportMetrics(),
    )


__all__ = ["make_initial_health", "make_initial_snapshot"]
