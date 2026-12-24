"""Narrow dependency boundary between the public facade and device runtime."""

from __future__ import annotations

from typing import Protocol

from ..capabilities.types import (
    CommandSemantic,
    DeviceCapabilities,
    TelemetrySemantic,
)
from ._device_info import DeviceInfo
from ._readings import RawNumber
from ._snapshot import HandSnapshot
from .can_configuration import CANConfiguration
from .commands import CommandHandle
from .config import DeviceConfig, PollingPlan
from .health import HealthStatus
from .sensor_info import SensorInfo


class DeviceRuntimeContract(Protocol):
    """Operations owned by the single actor-style device runtime."""

    def open(self) -> None: ...

    def close(self) -> None: ...

    def start_polling(self, plan: PollingPlan) -> None: ...

    def stop_polling(self) -> None: ...

    def submit(
        self,
        semantic: CommandSemantic,
        values: tuple[int | float, ...],
    ) -> CommandHandle: ...

    def read(self, semantic: TelemetrySemantic, timeout: float) -> object: ...

    def read_device_info(self, timeout: float) -> DeviceInfo: ...

    def read_sensor_info(self, timeout: float) -> dict[str, SensorInfo]: ...

    def read_can_configuration(self, timeout: float) -> CANConfiguration: ...

    def write_can_configuration(
        self, sub_index: int, payload: bytes, timeout: float
    ) -> None: ...

    def operate(
        self, operation: str, *, values: tuple[RawNumber, ...] = ()
    ) -> CommandHandle: ...

    def recover(self, timeout: float) -> None: ...

    def _get_profile(self) -> DeviceCapabilities: ...

    def get_snapshot(self) -> HandSnapshot: ...

    def wait_for_snapshot(
        self,
        previous: HandSnapshot,
        timeout: float,
        *,
        wake_on_command_feedback: bool = True,
    ) -> HandSnapshot: ...

    def get_health(self) -> HealthStatus: ...


class RuntimeFactory(Protocol):
    """Injectable constructor used only by :meth:`HandDevice.open`."""

    def __call__(
        self,
        *,
        transport: object,
        capabilities: DeviceCapabilities,
        config: DeviceConfig,
        initial_snapshot: HandSnapshot,
        initial_health: HealthStatus,
        clock: object | None,
        protocol_backend: object | None,
    ) -> DeviceRuntimeContract: ...


__all__ = ["DeviceRuntimeContract", "RuntimeFactory"]
