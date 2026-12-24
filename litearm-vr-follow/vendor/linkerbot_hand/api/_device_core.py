"""Lifecycle and routing core for the single public HandDevice facade."""

from __future__ import annotations

import math
import threading
from collections.abc import Hashable, Iterable
from functools import partial
from importlib import import_module
from typing import TYPE_CHECKING, NoReturn, TypeVar, cast

from ..capabilities.polling import resolve_poll_rates
from ..capabilities.types import (
    CommandSemantic,
    DeviceCapabilities,
    TelemetrySemantic,
)
from ..conversion.values import percent_to_raw_values, validate_command_values
from . import _readings as cached_readings
from ._initial_state import make_initial_health, make_initial_snapshot
from ._projections import project_device_info, project_sample, project_snapshot
from ._readings import RawNumber
from ._runtime_contract import DeviceRuntimeContract, RuntimeFactory
from ._snapshot import HandSnapshot as CachedSnapshot
from .commands import CommandHandle
from .config import DeviceConfig, PollingPlan
from .device_info import DeviceInfo
from .enums import ProtocolKind, TransportKind
from .errors import (
    ClosedError,
    LifecycleError,
    UnsupportedFirmwareError,
    UnsupportedOperationError,
    ValidationError,
)
from .health import HealthStatus
from .snapshot import HandSnapshot

if TYPE_CHECKING:
    from ..runtime._l30_probe import L30Probe
    from ..runtime.device_runtime import DeviceRuntime

_SampleT = TypeVar("_SampleT")


def _default_runtime_factory(
    *,
    transport: object,
    capabilities: DeviceCapabilities,
    config: DeviceConfig,
    initial_snapshot: CachedSnapshot,
    initial_health: HealthStatus,
    clock: object | None,
    protocol_backend: object | None,
    expected_fingerprint: Hashable | None = None,
    identity_context: str | None = None,
) -> DeviceRuntimeContract:
    """Import the concrete runtime only when the user explicitly opens."""

    try:
        module = import_module("linkerbot_hand.runtime.device_runtime")
        factory = cast("type[DeviceRuntime]", module.DeviceRuntime)
    except (ImportError, AttributeError) as error:
        raise LifecycleError(
            "the Hand SDK device runtime is unavailable",
            operation="open",
            model=capabilities.model,
            cause=error,
        ) from error
    return factory(
        transport=transport,
        capabilities=capabilities,
        config=config,
        initial_snapshot=initial_snapshot,
        initial_health=initial_health,
        clock=clock,
        protocol_backend=protocol_backend,
        expected_fingerprint=expected_fingerprint,
        identity_context=identity_context,
    )


class _DeviceCore:
    """Private mechanics shared by the public, typed facade methods."""

    def __init__(
        self,
        *,
        model: str,
        transport: object,
        side: str | None = None,
        protocol: ProtocolKind | str | None = None,
        config: DeviceConfig | None = None,
        clock: object | None = None,
        protocol_backend: object | None = None,
        runtime_factory: RuntimeFactory | None = None,
    ) -> None:
        # Delayed to avoid the transitional capability package importing
        # ``api.enums`` while ``api`` itself is still being initialized.
        from ..capabilities.registry import get_declared_capabilities

        if transport is None:
            raise ValidationError("transport must not be None")
        if config is not None and not isinstance(config, DeviceConfig):
            raise ValidationError("config must be DeviceConfig or None")
        if runtime_factory is not None and not callable(runtime_factory):
            raise ValidationError("runtime_factory must be callable or None")

        self._transport = transport
        self._config = DeviceConfig() if config is None else config
        capabilities = get_declared_capabilities(model, side=side, protocol=protocol)
        if capabilities.protocol is not ProtocolKind.MODBUS_RTU and (
            self._config.modbus_slave_id != 1
            or self._config.modbus_matrix_size is not None
        ):
            raise ValidationError("Modbus configuration requires protocol='modbus_rtu'")
        if (
            capabilities.protocol is ProtocolKind.MODBUS_RTU
            and capabilities.model in {"L6", "O6"}
            and self._config.modbus_matrix_size is not None
        ):
            raise ValidationError(
                f"{capabilities.model} Modbus does not support configuring matrix size"
            )
        if self._config.hop_transport is TransportKind.CAN:
            from linkerbot_transport.canfd import CANFDTransport

            if isinstance(transport, CANFDTransport):
                from ..discovery._minican import ClassicMiniCAN

                self._transport = ClassicMiniCAN(transport)
            if (
                capabilities.model not in {"L6", "O6", "O30", "A30"}
                or capabilities.protocol is not ProtocolKind.HOP
            ):
                raise ValidationError(
                    "classic HOP CAN requires L6, O6, O30 or A30 with protocol='hop'"
                )
            capabilities = get_declared_capabilities(
                model, side=side, protocol=protocol, transport_kind=TransportKind.CAN
            )
        if self._config.o30_request_id is not None:
            if capabilities.model != "O30":
                raise ValidationError("o30_request_id is only valid for O30")
            if protocol_backend is not None:
                raise ValidationError(
                    "use o30_request_id or protocol_backend, not both"
                )
        if self._config.hop_request_id is not None or self._config.hop_brs:
            if capabilities.protocol is not ProtocolKind.HOP:
                raise ValidationError("HOP configuration requires protocol='hop'")
            if protocol_backend is not None:
                raise ValidationError(
                    "use HOP configuration or protocol_backend, not both"
                )
        self._clock = clock
        self._protocol_backend = protocol_backend
        # Discovered hands and explicitly supplied backends already own an
        # address. Only an unbound L30 needs a read-only selection on first open.
        self._auto_l30 = (
            capabilities.model == "L30"
            and protocol is None
            and protocol_backend is None
            and runtime_factory is None
        )
        self._probe: L30Probe | None = None
        self._runtime_factory = (
            _default_runtime_factory if runtime_factory is None else runtime_factory
        )
        self._declared_capabilities = capabilities
        self._initial_snapshot = make_initial_snapshot(capabilities)
        self._initial_health = make_initial_health(capabilities)
        self._runtime: DeviceRuntimeContract | None = None
        self._transition_lock = threading.Lock()
        self._view_lock = threading.Lock()
        self._snapshot_view: HandSnapshot | None = None
        self._view_revision: tuple[int, int, int] | None = None

    def _create_runtime(self) -> DeviceRuntimeContract:
        capabilities = self._declared_capabilities
        backend = self._protocol_backend
        factory = self._runtime_factory
        health = self._initial_health
        if self._auto_l30:
            from ..runtime._l30_probe import L30Probe

            self._probe = L30Probe(self._transport, self._config, self._clock)
            capabilities, backend, fingerprint = self._probe.select()
            factory = partial(
                _default_runtime_factory, expected_fingerprint=fingerprint
            )
            health = make_initial_health(capabilities)
        runtime = factory(
            transport=self._transport,
            capabilities=capabilities,
            config=self._config,
            initial_snapshot=self._initial_snapshot,
            initial_health=health,
            clock=self._clock,
            protocol_backend=backend,
        )
        if runtime is None:
            raise LifecycleError(
                "runtime factory returned no runtime",
                operation="open",
                model=capabilities.model,
            )
        return runtime

    def _release_probe(self) -> None:
        if self._probe is not None:
            self._probe.close()
            self._probe = None

    def open(self) -> _DeviceCore:
        """Open and verify the device. An unbound L30 selects its protocol here."""

        with self._transition_lock:
            created = self._runtime is None
            if self._probe is not None:
                raise LifecycleError("retry close before reopening the L30 probe")
            try:
                if created:
                    self._runtime = self._create_runtime()
                assert self._runtime is not None
                self._runtime.open()
                # Keep the same physical connection through identity and baseline.
                self._release_probe()
            except BaseException as open_error:
                try:
                    self._close_locked()
                except BaseException as close_error:
                    raise LifecycleError(
                        "device open failed and runtime cleanup did not complete",
                        operation="open",
                        model=self._declared_capabilities.model,
                        cause=open_error,
                    ) from close_error
                if created:
                    self._runtime = None
                raise
            return self

    def close(self) -> None:
        """Stop accepting work and close the runtime with a bounded shutdown."""

        with self._transition_lock:
            self._close_locked()

    def _close_locked(self) -> None:
        try:
            if self._runtime is not None:
                self._runtime.close()
        finally:
            self._release_probe()

    def start_polling(self, plan: PollingPlan) -> None:
        """Start or atomically replace the SDK-owned polling plan."""

        if not isinstance(plan, PollingPlan):
            raise ValidationError("plan must be PollingPlan")
        self._validate_polling_plan(plan)
        self._require_runtime("start_polling").start_polling(plan)

    def stop_polling(self) -> None:
        """Stop periodic queries; repeated and closed calls are no-ops."""

        runtime = self._runtime
        if runtime is not None:
            runtime.stop_polling()

    @property
    def joint_names(self) -> tuple[str, ...]:
        """Return joint order explicitly, without repeating it in the API list."""
        return self._get_profile().joint_names

    def _get_profile(self) -> DeviceCapabilities:
        """Return declared or verified immutable capabilities without I/O."""

        runtime = self._runtime
        if runtime is None:
            return self._declared_capabilities
        return runtime._get_profile()

    def get_snapshot(self) -> HandSnapshot:
        """Return the current immutable cache reference without device I/O."""

        runtime = self._runtime
        source = self._initial_snapshot if runtime is None else runtime.get_snapshot()
        return self._project_snapshot(source)

    def _project_snapshot(self, source) -> HandSnapshot:
        # A cache read is not a new acquisition. Reuse the public immutable
        # projection until the cache revision or verified layout changes.
        capabilities = self._get_profile()
        key = (source.connection_generation, source.snapshot_sequence, id(capabilities))
        with self._view_lock:
            if self._view_revision == key and self._snapshot_view is not None:
                return self._snapshot_view
            view = project_snapshot(source, capabilities, previous=self._snapshot_view)
            self._snapshot_view, self._view_revision = view, key
            return view

    def _wait_for_snapshot(
        self,
        previous: HandSnapshot,
        timeout: float,
        *,
        wake_on_command_feedback: bool,
    ) -> HandSnapshot:
        """Wait for a cache revision or timeout without producing device I/O."""

        if not isinstance(previous, HandSnapshot):
            raise ValidationError("previous must be HandSnapshot")
        timeout_s = _coerce_timeout(timeout)
        source = getattr(previous, "_source", None)
        if source is None:
            raise ValidationError("previous must be a snapshot obtained from this SDK")
        result = self._require_runtime("wait_for_snapshot").wait_for_snapshot(
            source,
            timeout_s,
            wake_on_command_feedback=wake_on_command_feedback,
        )
        return self._project_snapshot(result)

    def get_health(self) -> HealthStatus:
        """Return cached lifecycle and scheduler health without device I/O."""

        runtime = self._runtime
        if runtime is None:
            return self._initial_health
        return runtime.get_health()

    def recover(self, timeout: float) -> None:
        """Wait for bounded recovery without replaying old targets.

        ``timeout`` bounds this caller's wait, including preparation; it does
        not cancel a shared recovery. DeviceConfig sets the execution budget
        and maximum read-only initialization attempts for each recovery cycle.
        """

        timeout_s = _coerce_timeout(timeout)
        self._require_runtime("recover").recover(timeout_s)

    def _submit_raw(
        self,
        semantic: CommandSemantic,
        values: Iterable[RawNumber],
        *,
        operation: str,
    ) -> CommandHandle:
        capabilities = self._get_profile()
        command = capabilities.command(semantic)
        if command is None:
            self._raise_unsupported(operation)
        normalized = validate_command_values(values, command, label=semantic.value)
        return self._require_runtime(operation).submit(semantic, normalized)

    def _submit_percent(
        self,
        semantic: CommandSemantic,
        values: Iterable[RawNumber],
        *,
        operation: str,
    ) -> CommandHandle:
        capabilities = self._get_profile()
        command = capabilities.command(semantic)
        if command is None:
            self._raise_unsupported(operation)
        normalized = percent_to_raw_values(
            values,
            command,
            operation=operation,
            model=capabilities.model,
        )
        return self._require_runtime(operation).submit(semantic, normalized)

    def _read(
        self,
        semantic: TelemetrySemantic,
        timeout: float,
        expected_type: type[_SampleT],
        *,
        operation: str,
    ) -> _SampleT:
        cached_type = (
            cached_readings.FaultSample
            if expected_type.__name__ == "FaultSample"
            else cached_readings._RawVectorSample
        )
        source = self._read_cached(semantic, timeout, cached_type, operation=operation)
        result = project_sample(source, self._get_profile(), semantic=semantic)
        if not isinstance(result, expected_type):
            raise LifecycleError(f"{operation} did not yield an available sample")
        return result

    def _read_cached(
        self,
        semantic: TelemetrySemantic,
        timeout: float,
        expected_type: type[_SampleT],
        *,
        operation: str,
    ) -> _SampleT:
        timeout_s = _coerce_timeout(timeout)
        capabilities = self._get_profile()
        if semantic in capabilities.firmware_unsupported_telemetry:
            raise UnsupportedFirmwareError(
                f"{capabilities.model} firmware {capabilities.identity.firmware or 'unknown'} "
                f"does not support {operation}",
                operation=operation,
                model=capabilities.model,
            )
        if capabilities.telemetry_channel(semantic) is None:
            self._raise_unsupported(operation)
        result = self._require_runtime(operation).read(semantic, timeout_s)
        if not isinstance(result, expected_type):
            raise LifecycleError(
                f"runtime returned {type(result).__name__} from {operation}",
                operation=operation,
                model=self._declared_capabilities.model,
            )
        return result

    def _read_device_info(self, timeout: float) -> DeviceInfo:
        operation = "get_device_info"
        timeout_s = _coerce_timeout(timeout)
        if not self._get_profile().operations.read_device_info:
            self._raise_unsupported(operation)
        return project_device_info(
            self._require_runtime(operation).read_device_info(timeout_s)
        )

    def _operate(self, operation: str) -> CommandHandle:
        capabilities = self._get_profile()
        if not getattr(capabilities.operations, operation):
            self._raise_unsupported(operation)
        return self._require_runtime(operation).operate(operation)

    def _validate_polling_plan(self, plan: PollingPlan) -> None:
        resolve_poll_rates(plan, self._get_profile())

    def _require_runtime(self, operation: str) -> DeviceRuntimeContract:
        runtime = self._runtime
        if runtime is None:
            raise ClosedError(
                f"{operation} requires an open device",
                operation=operation,
                model=self._declared_capabilities.model,
            )
        return runtime

    def _raise_unsupported(self, operation: str) -> NoReturn:
        raise UnsupportedOperationError(
            f"{self._declared_capabilities.model} does not support {operation}",
            operation=operation,
            model=self._declared_capabilities.model,
        )


def _coerce_timeout(timeout: float) -> float:
    if (
        isinstance(timeout, bool)
        or not isinstance(timeout, (int, float))
        or not math.isfinite(timeout)
        or timeout <= 0
    ):
        raise ValidationError("timeout must be finite and positive")
    return float(timeout)


__all__: list[str] = []
