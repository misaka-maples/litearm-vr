"""Transport-neutral lifecycle and message transport contracts."""

from __future__ import annotations

from collections.abc import Callable, Hashable, Iterable
from dataclasses import dataclass
from enum import Enum
from typing import Protocol, TypeVar, runtime_checkable

from .errors import ErrorCode
from .receipts import SendOutcome, SendReceipt, SendResult
from .routing import RouteSubscription

MessageT = TypeVar("MessageT")

# Bound each synchronous batch so shutdown can reject the next block.
_MAX_SEND_BATCH_FRAMES = 32


class TransportState(str, Enum):
    """Lifecycle state of one physical transport connection."""

    CLOSED = "closed"
    OPENING = "opening"
    OPEN = "open"
    CLOSING = "closing"
    FAULTED = "faulted"


@dataclass(frozen=True, slots=True)
class TransportHealth:
    """Immutable health snapshot for one physical transport instance.

    Traffic counters are cumulative across connection generations. Byte
    counters measure the CAN/CAN FD data field selected by DLC, or complete
    RTU frames including address and CRC. They exclude physical line encoding
    and inter-frame spacing.

    ``bus_errors`` is the cached SocketCAN driver bus_error counter, scoped to
    the kernel interface lifetime. It may reset independently of generation.
    None means unavailable; a driver-reported zero is not proof of no errors.
    """

    state: TransportState
    generation: int
    last_successful_tx_s: float | None
    last_successful_rx_s: float | None
    tx_age_s: float | None
    rx_age_s: float | None
    consecutive_errors: int
    last_error: str | None
    last_error_code: ErrorCode | None
    reconnect_count: int
    pending_tx: int
    route_count: int
    pending_rx: int
    max_pending_rx: int
    rx_frames: int
    routed_rx_frames: int
    route_misses: int
    rx_overflows: int
    stale_rx_frames: int
    route_key_errors: int
    route_registration_rejections: int
    dropped_rx_on_close: int
    tx_frames: int = 0
    tx_bytes: int = 0
    rx_bytes: int = 0
    bus_errors: int | None = None

    @property
    def connected(self) -> bool:
        """Return whether the transport is currently open."""

        return self.state is TransportState.OPEN


@runtime_checkable
class TransportLifecycle(Protocol):
    """Lifecycle shared by message, request-response and cyclic transports."""

    def open(self) -> None:
        """Open the physical transport idempotently."""
        ...

    def close(self) -> None:
        """Close the physical transport idempotently."""
        ...

    def recover(self) -> None:
        """Replace a failed connection without replaying prior traffic."""
        ...

    def get_health(self) -> TransportHealth:
        """Return a non-blocking cached health snapshot."""
        ...


@runtime_checkable
class MessageTransport(TransportLifecycle, Protocol[MessageT]):
    """Route-based transport for discrete protocol messages."""

    def send(self, message: MessageT) -> SendReceipt:
        """Accept one message and return its physical-send receipt."""
        ...

    def subscribe_route(
        self,
        route_key: Hashable,
        *,
        queue_capacity: int | None = None,
        on_available: Callable[[], None] | None = None,
    ) -> RouteSubscription[MessageT, Hashable]:
        """Open one route with an optional synchronous availability notifier."""
        ...

    def subscribe_routes(
        self,
        route_keys: Iterable[Hashable],
        *,
        queue_capacity: int | None = None,
        on_available: Callable[[], None] | None = None,
    ) -> RouteSubscription[MessageT, Hashable]:
        """Open one route group with an optional availability notifier."""
        ...


__all__ = [
    "MessageTransport",
    "SendOutcome",
    "SendReceipt",
    "SendResult",
    "TransportHealth",
    "TransportLifecycle",
    "TransportState",
]
