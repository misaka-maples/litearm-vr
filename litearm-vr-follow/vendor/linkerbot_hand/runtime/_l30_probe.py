"""Resolve an unaddressed L30 before allocating its permanent runtime routes."""

from __future__ import annotations

from collections.abc import Hashable

from linkerbot_transport import SendReceipt

from ..api.config import DeviceConfig
from ..api.errors import HandError
from ..capabilities.registry import get_declared_capabilities
from ..capabilities.types import DeviceCapabilities
from ..discovery._engine import select_l30_endpoint
from ..discovery.contracts import DiscoveryConfig
from ..protocols.base import ProtocolBackend
from ..protocols.registry import create_protocol_backend
from ._clock import resolve_clock
from ._errors import as_hand_error
from ._transport_binding import TransportBinding


class L30Probe(TransportBinding):
    """Short-lived reader sharing the channel and TX arbiter with the real hand."""

    _ENDPOINT = ("l30", "discovery")

    def __init__(self, transport: object, config: DeviceConfig, clock: object | None):
        super().__init__(
            transport,
            endpoint_id=self._ENDPOINT,
            fifo_capacity=config.mailbox_capacity,
            join_timeout_s=config.shutdown_timeout_s,
            clock=resolve_clock(clock),
        )
        self._scan = DiscoveryConfig(response_timeout_s=config.identity_timeout_s)

    def send(self, message: object) -> SendReceipt:
        """Use the existing single writer, even if another hand shares this bus."""
        return self.submit(
            (message,),
            request_interval_s=0,
            endpoint_id=self._ENDPOINT,
            latest_family=None,
            priority=100,
            deadline_at_s=None,
        )

    def select(self) -> tuple[DeviceCapabilities, ProtocolBackend, Hashable]:
        """Return the binding and the fingerprint to verify before baseline."""
        try:
            self.open()
            protocol, node_id, fingerprint = select_l30_endpoint(self, self._scan)
        except HandError:
            raise
        except Exception as error:
            raise as_hand_error(
                error, operation="open", model="L30", generation=0
            ) from error
        capabilities = get_declared_capabilities("L30", protocol=protocol)
        backend = create_protocol_backend(capabilities, l30_node_id=node_id)
        return capabilities, backend, fingerprint
