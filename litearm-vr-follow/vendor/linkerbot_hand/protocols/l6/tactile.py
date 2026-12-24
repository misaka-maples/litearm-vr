"""L6 five-finger 12 by 6 tactile transaction."""

from ...capabilities.types import DeviceCapabilities
from ..base import ProtocolTransaction
from ..common.tactile import matrix_12x6_tactile_transaction


def l6_tactile_transaction(
    capabilities: DeviceCapabilities,
) -> ProtocolTransaction:
    """Build a complete ``B1..B5 C6`` transaction gated by each finger."""

    return matrix_12x6_tactile_transaction(capabilities)


__all__ = ["l6_tactile_transaction"]
