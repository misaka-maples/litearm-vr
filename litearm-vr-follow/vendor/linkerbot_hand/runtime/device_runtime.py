"""Concrete actor-style runtime behind the single public ``HandDevice``."""

from __future__ import annotations

import threading
from collections.abc import Hashable
from dataclasses import replace
from typing import cast

from ..api._device_info import DeviceInfo
from ..api._readings import RawNumber
from ..api._snapshot import HandSnapshot
from ..api.can_configuration import CANConfiguration
from ..api.commands import AckSupport, CommandHandle
from ..api.config import DeviceConfig, PollingPlan
from ..api.enums import ReadMode
from ..api.errors import (
    ClosedError,
    DeviceNotReadyError,
    LifecycleError,
    TimeoutError,
    UnsupportedFirmwareError,
    UnsupportedOperationError,
    ValidationError,
)
from ..api.health import HealthStatus
from ..api.sensor_info import SensorInfo
from ..capabilities.types import (
    CommandSemantic,
    DeviceCapabilities,
    TelemetrySemantic,
)
from ..protocols.base import ProtocolBackend
from ..protocols.registry import create_protocol_backend
from ._can_configuration import (
    CAN_CONFIGURATION_KEY,
    CANConfigurationBackend,
    CANConfigurationWrite,
)
from ._clock import resolve_clock
from ._device_actor import DeviceActor
from ._errors import as_hand_error, fresh_error
from ._operation_ticket import OperationTicket
from ._runtime_state import RuntimeState
from ._transport_binding import TransportBinding
from .command_scheduler import CommandIngress
from .metrics import RuntimeMetrics
from .poll_scheduler import PollScheduler
from .snapshot_store import SnapshotStore
from .transactions import DEVICE_INFO_KEY, SENSOR_INFO_KEY, TransactionCoordinator


class DeviceRuntime:
    """Own one device lifecycle and expose only bounded/cache-safe operations."""

    def __init__(
        self,
        *,
        transport: object,
        capabilities: DeviceCapabilities,
        config: DeviceConfig,
        initial_snapshot: HandSnapshot,
        initial_health: HealthStatus,
        clock: object | None,
        protocol_backend: object | None,
        expected_fingerprint: Hashable | None = None,
        identity_context: str | None = None,
    ) -> None:
        if not isinstance(capabilities, DeviceCapabilities):
            raise ValidationError("capabilities must be DeviceCapabilities")
        if not isinstance(config, DeviceConfig):
            raise ValidationError("config must be DeviceConfig")
        self._clock = resolve_clock(clock)
        self._backend = _resolve_backend(protocol_backend, capabilities, config)
        self._config = config
        self._state = RuntimeState(
            capabilities,
            expected_fingerprint=expected_fingerprint,
            identity_context=identity_context,
        )
        self._wake = threading.Event()
        self._commands = CommandIngress(
            discrete_capacity=config.discrete_queue_capacity,
            monotonic=self._clock.monotonic,
            wake=self._wake.set,
        )
        self._transactions = TransactionCoordinator(
            waiter_capacity=config.mailbox_capacity,
            clock=self._clock,
            wake=self._wake.set,
        )
        self._polling = PollScheduler(capabilities)
        self._snapshot_store = SnapshotStore(capabilities, initial_snapshot)
        self._metrics = RuntimeMetrics(initial_health)
        self._binding = TransportBinding(
            transport,
            endpoint_id=self._backend.endpoint_id,
            fifo_capacity=config.mailbox_capacity,
            join_timeout_s=config.shutdown_timeout_s,
            clock=self._clock,
        )
        self._actor = DeviceActor(
            config=config,
            backend=self._backend,
            binding=self._binding,
            state=self._state,
            commands=self._commands,
            transactions=self._transactions,
            polling=self._polling,
            snapshot_store=self._snapshot_store,
            metrics=self._metrics,
            clock=self._clock,
            wake=self._wake,
        )
        self._operation_lock = threading.RLock()
        self._opened = False
        self._close_incomplete = False

    def open(self) -> None:
        """Open transport, verify identity, and read baseline exactly once."""

        with self._operation_lock:
            if self._opened:
                if self._state.admitting():
                    return
                raise DeviceNotReadyError(
                    "device runtime is open but faulted; call recover() or close()",
                    operation="open",
                    model=self._state.declared.model,
                    generation=self._state.generation(),
                )
            if self._close_incomplete:
                raise LifecycleError(
                    "retry close before reopening the device runtime",
                    operation="open",
                    model=self._state.declared.model,
                )
            self._state.begin_open()
            self._metrics.opening()
            # Even acquiring the physical lease can leave cleanup pending.
            # Keep close retryable until initialization or rollback completes.
            self._close_incomplete = True
            try:
                self._binding.open()
                self._opened = True
                ticket = self._actor.start()
                self._wait_ticket(ticket, self._config.shutdown_timeout_s, "open")
                self._close_incomplete = False
            except Exception as error:
                self._cleanup_failed_open()
                classified = as_hand_error(
                    error,
                    operation="open",
                    model=self._state.declared.model,
                    generation=self._state.generation(),
                )
                raise classified from error

    def close(self) -> None:
        """Stop admission, invalidate cache, and boundedly release all workers."""

        with self._operation_lock:
            if not self._opened and not self._close_incomplete:
                return
            self._state.begin_close()
            generation = self._state.generation()
            closed = ClosedError(
                "device runtime is closing",
                operation="close",
                model=self._state.declared.model,
                generation=generation,
            )
            self._metrics.closing()
            self._commands.reject_new(closed)
            self._commands.fail_pending(closed)
            self._transactions.reject_new(closed)
            self._transactions.fail_all(closed)
            self._polling.stop()
            error: BaseException | None = None
            try:
                self._binding.stop_admission_and_drain()
            except Exception as drain_error:  # noqa: BLE001 - shutdown boundary
                error = drain_error
            try:
                self._actor.stop(timeout_s=self._config.shutdown_timeout_s)
            except Exception as actor_error:  # noqa: BLE001 - shutdown boundary
                if error is None:
                    error = actor_error
            generation = self._state.generation()
            if generation > 0:
                try:
                    self._snapshot_store.invalidate(
                        generation=generation,
                        captured_at=self._clock.time(),
                    )
                except Exception as snapshot_error:  # noqa: BLE001 - cleanup must continue
                    if error is None:
                        error = snapshot_error
            try:
                self._binding.close()
            except Exception as binding_error:  # noqa: BLE001 - shutdown boundary
                if error is None:
                    error = binding_error
            if error is not None:
                self._close_incomplete = True
                classified = LifecycleError(
                    "device runtime did not close cleanly",
                    operation="close",
                    model=self._state.declared.model,
                    generation=generation,
                    cause=error,
                )
                self._metrics.faulted(classified)
                raise classified from error
            self._opened = False
            self._close_incomplete = False
            self._metrics.closed()

    def start_polling(self, plan: PollingPlan) -> None:
        """Install or atomically replace the sole periodic query plan."""

        with self._operation_lock:
            operation = "start_polling"
            if not self._opened:
                raise ClosedError(
                    "start_polling requires an open device",
                    operation=operation,
                    model=self._state.declared.model,
                )
            error = DeviceNotReadyError(
                "start_polling requires a verified connection",
                operation=operation,
                model=self._state.declared.model,
                generation=self._state.generation(),
            )
            changed = self._state.run_if_admitting(
                lambda: self._polling.replace(plan, now=self._clock.monotonic()),
                error=error,
            )
            if changed:
                self._wake.set()

    def stop_polling(self) -> None:
        """Cancel future polls and boundedly drain any poll already in flight."""

        with self._operation_lock:
            changed = self._polling.stop()
            canceled = self._transactions.cancel_polls()
            if changed or canceled:
                self._wake.set()
            if not self._polling.wait_idle(
                clock=self._clock,
                timeout_s=self._config.shutdown_timeout_s,
            ):
                raise TimeoutError(
                    "polling transaction did not stop before shutdown deadline",
                    operation="stop_polling",
                    model=self._state.declared.model,
                    generation=self._state.generation(),
                )

    def submit(
        self,
        semantic: CommandSemantic,
        values: tuple[int | float, ...],
    ) -> CommandHandle:
        """Accept a validated command into a latest slot or bounded FIFO."""

        self._require_ready(f"set_{semantic.value}")
        capabilities = self._state.capabilities()
        command = capabilities.command(semantic)
        if command is None:
            raise UnsupportedOperationError(
                f"{capabilities.model} does not support {semantic.value}",
                operation=f"set_{semantic.value}",
                model=capabilities.model,
            )
        return self._commands.submit(
            semantic,
            values,
            ack_support=command.ack_support,
        )

    def read(self, semantic: TelemetrySemantic, timeout: float) -> object:
        """Return a post-call fresh sample, coalescing an equivalent transaction."""

        self._require_ready(f"get_{semantic.value}")
        capabilities = self._state.capabilities()
        if semantic in capabilities.firmware_unsupported_telemetry:
            raise UnsupportedFirmwareError(
                f"{capabilities.model} firmware "
                f"{capabilities.identity.firmware or 'unknown'} does not support "
                f"{semantic.value}",
                operation=f"get_{semantic.value}",
                model=capabilities.model,
                generation=self._state.generation(),
            )
        telemetry = capabilities.telemetry_channel(semantic)
        if telemetry is None:
            raise UnsupportedOperationError(
                f"{semantic.value} telemetry is unsupported"
            )
        if not telemetry.device_queried:
            sample = self._snapshot_store.sample(
                semantic,
                captured_at=self._clock.time(),
                monotonic_now=self._clock.monotonic(),
            )
            if (
                telemetry.read_mode
                in {ReadMode.COMMAND_CACHE, ReadMode.COMMAND_RESPONSE}
                and sample is not None
                and sample.meta.valid
            ):
                return sample
            raise UnsupportedOperationError(
                f"{semantic.value} has no active query transaction",
                operation=f"get_{semantic.value}",
                model=self._state.declared.model,
            )
        start_sequence = self._snapshot_store.sequence(semantic)
        waiter = self._transactions.request(
            semantic,
            start_sequence=start_sequence,
            deadline_s=self._clock.monotonic() + timeout,
        )
        return waiter.wait()

    def read_device_info(self, timeout: float) -> DeviceInfo:
        """Actively refresh identity and reject a replacement device."""

        self._require_ready("get_device_info")
        waiter = self._transactions.request(
            DEVICE_INFO_KEY,
            start_sequence=self._snapshot_store.device_info_sequence,
            deadline_s=self._clock.monotonic() + timeout,
        )
        result = waiter.wait()
        if not isinstance(result, DeviceInfo):
            raise LifecycleError("identity transaction returned an invalid type")
        return result

    def read_sensor_info(self, timeout: float) -> dict[str, SensorInfo]:
        self._require_ready("get_sensor_info")
        result = self._transactions.request(
            SENSOR_INFO_KEY,
            start_sequence=0,
            deadline_s=self._clock.monotonic() + timeout,
        ).wait()
        if not isinstance(result, dict):
            raise LifecycleError("sensor information returned an invalid type")
        return cast(dict[str, SensorInfo], result)

    def read_can_configuration(self, timeout: float) -> CANConfiguration:
        self._require_ready("get_can_configuration")
        if not self._state.capabilities().operations.read_can_configuration:
            raise UnsupportedOperationError("CAN configuration is unsupported")
        waiter = self._transactions.request(
            CAN_CONFIGURATION_KEY,
            start_sequence=0,
            deadline_s=self._clock.monotonic() + timeout,
        )
        result = waiter.wait()
        if not isinstance(result, CANConfiguration):
            raise LifecycleError(
                "CAN configuration transaction returned an invalid type"
            )
        return result

    def write_can_configuration(
        self, sub_index: int, payload: bytes, timeout: float
    ) -> None:
        # Same lock as start_polling/stop_polling/recover/close: the test and
        # exclusive write admission form a single lifecycle transition.
        with self._operation_lock:
            self._require_ready("set_can_configuration")
            if not self._state.capabilities().operations.write_can_configuration:
                raise UnsupportedOperationError("CAN configuration is unsupported")
            if self._polling.plan is not None:
                raise LifecycleError(
                    "stop_polling() before changing CAN ID, BRS or bitrates",
                    operation="set_can_configuration",
                )
            backend = cast(CANConfigurationBackend, self._backend)
            backend.can_configuration_write(
                sub_index, payload
            )  # Validate before admission changes.
            key = CANConfigurationWrite(
                sub_index, payload, self._clock.monotonic() + timeout
            )
            error = DeviceNotReadyError(
                "CAN settings are changing; reconnect with the new configuration"
            )
            try:
                self._state.stop_admission()
                self._actor.begin_can_reconfiguration()
                self._commands.reject_new(error)
                self._commands.fail_pending(error)
                waiter = self._transactions.request_exclusive(
                    key,
                    start_sequence=0,
                    deadline_s=key.deadline_s,
                    error=error,
                )
                waiter.wait()
            finally:
                self.close()

    def operate(
        self, operation: str, *, values: tuple[RawNumber, ...] = ()
    ) -> CommandHandle:
        """Accept one capability-checked discrete operation."""

        self._require_ready(operation)
        capabilities = self._state.capabilities()
        if not getattr(capabilities.operations, operation, False):
            raise UnsupportedOperationError(
                f"{capabilities.model} does not support {operation}",
                operation=operation,
                model=capabilities.model,
            )
        ack_support = (
            AckSupport.SUPPORTED
            if operation in capabilities.operations.acknowledged_operations
            else AckSupport.UNSUPPORTED
        )
        return self._commands.submit_operation(
            operation,
            ack_support=ack_support,
            values=values,
        )

    def recover(self, timeout: float) -> None:
        """Recover safely without retaining or replaying prior commands."""

        deadline = self._clock.monotonic() + timeout
        if not self._operation_lock.acquire(timeout=timeout):
            raise TimeoutError("recover timed out waiting for lifecycle admission")
        try:
            if not self._opened or not self._actor.alive:
                raise ClosedError(
                    "recover requires an open device",
                    operation="recover",
                    model=self._state.declared.model,
                )
            if self._clock.monotonic() >= deadline:
                raise TimeoutError("recover timed out before preparation")
            ticket = self._actor.request_recovery(preparation_deadline_s=deadline)
        finally:
            self._operation_lock.release()
        self._wait_ticket(
            ticket, max(0.0, deadline - self._clock.monotonic()), "recover"
        )

    def _get_profile(self) -> DeviceCapabilities:
        """Return declared or verified capabilities without I/O."""

        return self._state.capabilities()

    def get_snapshot(self) -> HandSnapshot:
        """Return immutable cached state without transport or protocol access."""

        return self._snapshot_store.view(
            captured_at=self._clock.time(),
            monotonic_now=self._clock.monotonic(),
        )

    def wait_for_snapshot(
        self,
        previous: HandSnapshot,
        timeout: float,
        *,
        wake_on_command_feedback: bool = True,
    ) -> HandSnapshot:
        """Wait for a visible cache revision without accessing the transport."""

        changed = self._snapshot_store.wait_for_change(
            connection_generation=previous.connection_generation,
            snapshot_sequence=previous.snapshot_sequence,
            timeout_s=timeout,
            wake_on_command_feedback=wake_on_command_feedback,
        )
        return (
            self.get_snapshot()
            if changed is None
            else replace(changed, captured_at=self._clock.time())
        )

    def get_health(self) -> HealthStatus:
        """Return cached runtime/transport metrics without device traffic."""

        transport_health = None
        arbiter_health = None
        if self._opened:
            try:
                transport_health = self._binding.get_health()
            except Exception:  # noqa: BLE001 - concurrent close has no health I/O
                transport_health = None
            try:
                arbiter_health = self._binding.get_arbiter_health()
            except Exception:  # noqa: BLE001 - recovery must not block health
                arbiter_health = None
        return self._metrics.health(
            now=self._clock.monotonic(),
            captured_at=self._clock.time(),
            capabilities=self._state.capabilities(),
            commands=self._commands,
            polling=self._polling,
            snapshot_store=self._snapshot_store,
            transport=transport_health,
            arbiter=arbiter_health,
        )

    def _require_ready(self, operation: str) -> None:
        if not self._opened:
            raise ClosedError(
                f"{operation} requires an open device",
                operation=operation,
                model=self._state.declared.model,
            )
        if not self._state.admitting():
            self._transactions.raise_if_rejected()
            raise DeviceNotReadyError(
                f"{operation} requires a verified connection",
                operation=operation,
                model=self._state.declared.model,
                generation=self._state.generation(),
            )

    def _wait_ticket(
        self, ticket: OperationTicket, timeout_s: float, operation: str
    ) -> None:
        deadline = self._clock.monotonic() + timeout_s
        while not ticket.event.is_set():
            # Only the initial open ticket has a stage-based budget. Recovery
            # callers retain their independent, fixed waiting deadlines.
            stage_deadline = ticket.deadline_at_s
            remaining = (
                deadline if stage_deadline is None else stage_deadline
            ) - self._clock.monotonic()
            if remaining <= 0:
                raise TimeoutError(
                    f"{operation} did not complete before timeout",
                    operation=operation,
                    model=self._state.declared.model,
                    generation=self._state.generation(),
                )
            self._clock.wait(ticket.event, remaining)
        if ticket.error is not None:
            raise fresh_error(ticket.error)

    def _cleanup_failed_open(self) -> None:
        self.close()


def _resolve_backend(
    backend: object | None,
    capabilities: DeviceCapabilities,
    config: DeviceConfig,
) -> ProtocolBackend:
    if backend is None:
        backend = create_protocol_backend(
            capabilities,
            o30_request_id=config.o30_request_id,
            hop_request_id=config.hop_request_id,
            hop_brs=config.hop_brs,
            o30_tactile_batch_reads=config.o30_tactile_batch_reads,
            modbus_slave_id=config.modbus_slave_id,
            modbus_matrix_size=config.modbus_matrix_size,
            modbus_timeout_s=config.transaction_timeout_s or 0.2,
            identity_timeout_s=config.identity_timeout_s,
        )
    for name in (
        "identity_transaction",
        "baseline_semantics",
        "command_transaction",
        "read_transaction",
        "operation_transaction",
        "decode_report",
    ):
        if not callable(getattr(backend, name, None)):
            raise LifecycleError(f"protocol backend must provide callable {name}()")
    candidate = cast(ProtocolBackend, backend)
    try:
        hash(candidate.endpoint_id)
    except (AttributeError, TypeError) as error:
        raise LifecycleError("protocol backend endpoint_id must be hashable") from error
    try:
        route_keys = candidate.route_keys
    except AttributeError as error:
        raise LifecycleError("protocol backend must provide route_keys") from error
    if not isinstance(route_keys, tuple) or not route_keys:
        raise LifecycleError("protocol backend route_keys must be a non-empty tuple")
    try:
        unique_route_keys = set(route_keys)
    except TypeError as error:
        raise LifecycleError("protocol backend route_keys must be hashable") from error
    if len(unique_route_keys) != len(route_keys):
        raise LifecycleError("protocol backend route_keys must be unique")
    return candidate


__all__ = ["DeviceRuntime"]
