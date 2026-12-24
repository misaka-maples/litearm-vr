"""One response-gated RTU bus owner shared by all slave endpoints."""

from __future__ import annotations

import threading
import time
from collections.abc import Callable
from dataclasses import dataclass

from .._managed import ManagedMessageTransport
from ..errors import ClosedError, TimeoutError, TransportError, ValidationError
from ..rs485.serial import SerialConfig, SerialFactory, open_serial, positive_seconds
from .codec import (
    ModbusRequest,
    ModbusResponse,
    RTUResponseFramer,
    decode_response,
    encode_request,
)


@dataclass(frozen=True, slots=True)
class ModbusRTUTransportKey:
    """Physical bus identity; slave ID and model deliberately do not participate."""

    port: str
    serial: SerialConfig
    late_response_guard_s: float
    inter_frame_s: float
    factory_identity: int | None
    bus_acquire_timeout_s: float


@dataclass(slots=True)
class _RTUBusTiming:
    """Quiet deadlines survive dispatcher replacement on this transport.

    Access is under the active dispatcher's condition; lifecycle serialization
    stops that dispatcher before allowing a replacement to use these values.
    """

    not_before: float = 0.0
    discard_until: float = 0.0


class _RTUDispatcher:
    def __init__(
        self,
        config: SerialConfig,
        factory: SerialFactory,
        *,
        inter_frame_s: float,
        late_response_guard_s: float,
        on_bus_error: Callable[[Exception], None],
        on_timeout: Callable[[Exception], None],
        bus_acquire_timeout_s: float,
        timing: _RTUBusTiming,
    ) -> None:
        self._config = config
        self._inter_frame_s = inter_frame_s
        self._late_response_guard_s = late_response_guard_s
        self._on_bus_error = on_bus_error
        self._on_timeout = on_timeout
        self._bus_acquire_timeout_s = bus_acquire_timeout_s
        self._condition = threading.Condition(threading.RLock())
        self._bus_changed = threading.Event()
        self._stopped = False
        self._pending: ModbusRequest | None = None
        self._deadline = 0.0
        self._timing = timing
        self._callbacks: set[Callable[[ModbusResponse], None]] = set()
        self._thread = threading.Thread(
            target=self._receive, name=f"modbus-rtu:{config.port}", daemon=True
        )
        try:
            self._port = factory(config)
        except BaseException as error:
            classified = (
                error
                if isinstance(error, TransportError)
                else TransportError(str(error), cause=error)
            )
            failed_port = getattr(error, "_failed_serial_port", None)
            if failed_port is not None:
                self._port = failed_port
                setattr(classified, "_failed_dispatcher", self)
            if classified is error:
                raise
            raise classified from error
        # Drain replies from an earlier connection, including a different
        # transport instance that previously owned this physical port.
        self._quarantine_from(time.monotonic())
        try:
            self._thread.start()
        except BaseException as error:
            classified = (
                error
                if isinstance(error, TransportError)
                else TransportError(str(error), cause=error)
            )
            try:
                self.stop()
            except BaseException:
                # ManagedMessageTransport retains the dispatcher for an
                # explicit cleanup retry, preserving the startup exception.
                setattr(classified, "_failed_dispatcher", self)
            if classified is error:
                raise
            raise classified from error

    def _quarantine_from(self, deadline: float) -> None:
        self._timing.discard_until = max(
            self._timing.discard_until, deadline + self._late_response_guard_s
        )
        self._timing.not_before = max(
            self._timing.not_before, self._timing.discard_until
        )

    def subscribe(self, callback: Callable[[ModbusResponse], None]) -> None:
        with self._condition:
            self._callbacks.add(callback)

    def unsubscribe(self, callback: Callable[[ModbusResponse], None]) -> None:
        with self._condition:
            self._callbacks.discard(callback)

    def send_now(self, request: ModbusRequest) -> None:
        frame = encode_request(request)
        self._acquire_bus()
        try:
            # Drop anything that predates this request. Ownership remains held
            # through the response deadline, even after send() returns its receipt.
            try:
                self._port.reset_input_buffer()
                self._pending = request
                bits = 1 + 8 + self._config.stopbits + (self._config.parity != "N")
                submission_time = len(frame) * bits / self._config.baudrate
                mode = self._config.rs485_mode
                if mode is not None:
                    submission_time += mode.delay_before_tx + mode.delay_before_rx
                self._deadline = (
                    time.monotonic() + submission_time + request.response_timeout_s
                )
                written = self._port.write(frame)
                if written != len(frame):
                    raise TransportError(
                        f"short serial write: {written} of {len(frame)} bytes"
                    )
                # write() can complete before the adapter finishes transmission.
                submitted_at = time.monotonic() + submission_time
                self._deadline = submitted_at + request.response_timeout_s
                self._notify_waiters()
            except Exception as error:
                self._quarantine_from(
                    max(time.monotonic(), self._deadline)
                    if self._pending is not None
                    else time.monotonic()
                )
                self._pending = None
                self._stopped = True
                self._notify_waiters()
                self._on_bus_error(error)
                raise
            # The receipt starts callers' response windows. Release the lock
            # while awaiting estimated TX completion so RX and close can run.
            # A valid reply proves submission finished, even if write() had
            # already spent part of this conservative estimate transmitting.
            while not self._stopped and self._pending is request:
                remaining = submitted_at - time.monotonic()
                if remaining <= 0:
                    break
                self._condition.wait(remaining)
            if self._stopped:
                raise ClosedError("RTU connection stopped during transmission")
        finally:
            self._condition.release()

    def _notify_waiters(self) -> None:
        # Rotate under the condition lock: admissions can wait without an
        # unbounded Condition.wait() lock reacquisition behind another write.
        self._bus_changed.set()
        self._bus_changed = threading.Event()
        self._condition.notify_all()

    def _acquire_bus(self) -> None:
        """Return holding the serial lock, with the whole admission bounded."""
        deadline = time.monotonic() + self._bus_acquire_timeout_s
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise TimeoutError("RTU bus acquisition timed out before transmission")
            if not self._condition.acquire(
                timeout=min(remaining, threading.TIMEOUT_MAX)
            ):
                continue
            try:
                if self._stopped:
                    raise ClosedError("RTU connection is stopping")
                now = time.monotonic()
                remaining = deadline - now
                if remaining <= 0:
                    raise TimeoutError(
                        "RTU bus acquisition timed out before transmission"
                    )
                quiet_remaining = self._timing.not_before - now
                if self._pending is None and quiet_remaining <= 0:
                    return
                changed = self._bus_changed
                wait_s = (
                    remaining
                    if self._pending is not None
                    else min(remaining, quiet_remaining)
                )
            except BaseException:
                self._condition.release()
                raise
            self._condition.release()
            changed.wait(min(wait_s, threading.TIMEOUT_MAX))

    def stop(self) -> None:
        with self._condition:
            if self._pending is not None:
                self._quarantine_from(max(time.monotonic(), self._deadline))
            self._stopped = True
            self._pending = None
            self._notify_waiters()
        # Closing wakes platform serial reads; read_timeout also bounds backends
        # that do not support asynchronous cancellation.
        try:
            self._port.close()
        finally:
            if (
                self._thread.ident is not None
                and self._thread is not threading.current_thread()
            ):
                self._thread.join(timeout=max(1.0, self._config.read_timeout_s * 2))
                if self._thread.is_alive():
                    raise TransportError("RTU receive worker did not stop")

    def _receive(self) -> None:
        framer = RTUResponseFramer()
        try:
            while True:
                with self._condition:
                    if self._stopped:
                        return
                    # Reads and writes share this lock so pre-request bytes
                    # cannot cross reset_input_buffer into the next request.
                    waiting = self._port.in_waiting
                    data = self._port.read(min(waiting, 256)) if waiting else b""
                    now = time.monotonic()
                    timed_out: ModbusRequest | None = None
                    deliveries: list[tuple[ModbusResponse, tuple[Callable, ...]]] = []
                    if self._pending is not None and now >= self._deadline:
                        timed_out = self._pending
                        self._pending = None
                        self._quarantine_from(now)
                        framer = RTUResponseFramer()
                        self._notify_waiters()
                    if self._pending is None:
                        if data:
                            # Quarantine late traffic; it cannot satisfy a new
                            # request. Continuous noise also prevents bus reuse.
                            self._timing.not_before = max(
                                self._timing.not_before, now + self._inter_frame_s
                            )
                            if now < self._timing.discard_until:
                                self._quarantine_from(now)
                        framer = RTUResponseFramer()
                    else:
                        for frame in framer.feed(data, request=self._pending):
                            response = decode_response(self._pending, frame)
                            if response is None:
                                continue
                            self._pending = None
                            self._timing.not_before = now + self._inter_frame_s
                            deliveries.append((response, tuple(self._callbacks)))
                            framer = RTUResponseFramer()
                            self._notify_waiters()
                            break
                    if not data and timed_out is None:
                        # in_waiting already bounds each read. A serial read
                        # timeout is not a suitable buffered-data poll interval.
                        wait_s = min(self._config.read_timeout_s, 0.005)
                        if self._pending is not None:
                            wait_s = min(wait_s, max(0.0, self._deadline - now))
                        self._condition.wait(wait_s)
                if timed_out is not None:
                    self._on_timeout(
                        TimeoutError(
                            f"Modbus slave {timed_out.slave_id} response timed out"
                        )
                    )
                for response, callbacks in deliveries:
                    for callback in callbacks:
                        callback(response)
        except Exception as error:
            with self._condition:
                if self._stopped:
                    return
                if self._pending is not None:
                    self._quarantine_from(max(time.monotonic(), self._deadline))
                self._stopped = True
                self._pending = None
                self._notify_waiters()
            self._on_bus_error(error)


class ModbusRTUTransport(ManagedMessageTransport):
    """Lazy serial transport for generic Modbus register devices over RS485.

    Use one instance (or the same pool key) per physical bus. ``send`` receipts
    complete after estimated transmission (including configured RTS delays),
    or earlier on a valid reply. Device replies arrive separately through
    ``ModbusRouteKey(slave_id)`` subscriptions. The bus remains reserved until
    a reply or the request's timeout. No writes are retried automatically.

    Default framing is 115200 8N1 with auto-direction USB adapters. Native RTS
    control is optional in SerialConfig. Adapters that echo TX must have echo
    disabled: an FC06 echo is indistinguishable from its device acknowledgement.
    """

    def __init__(
        self,
        port: str | SerialConfig,
        *,
        baudrate: int = 115200,
        late_response_guard_s: float = 0.2,
        inter_frame_s: float | None = None,
        serial_factory: SerialFactory | None = None,
        bus_acquire_timeout_s: float = 1.0,
    ) -> None:
        config = (
            port if isinstance(port, SerialConfig) else SerialConfig(port, baudrate)
        )
        if isinstance(port, SerialConfig) and baudrate != 115200:
            raise ValidationError("set baudrate in SerialConfig when passing a config")
        positive_seconds(late_response_guard_s, "late_response_guard_s")
        positive_seconds(bus_acquire_timeout_s, "bus_acquire_timeout_s")
        bits = 1 + 8 + config.stopbits + (config.parity != "N")
        minimum_gap = (
            0.00175 if config.baudrate > 19200 else 3.5 * bits / config.baudrate
        )
        gap = minimum_gap if inter_frame_s is None else inter_frame_s
        positive_seconds(gap, "inter_frame_s")
        if gap < minimum_gap:
            raise ValidationError("inter_frame_s is shorter than the RTU minimum")
        if serial_factory is not None and not callable(serial_factory):
            raise ValidationError("serial_factory must be callable")
        self.serial_config = config
        timing = _RTUBusTiming()
        self._key = ModbusRTUTransportKey(
            config.port_identity,
            # Normalize aliases so /dev/serial/by-id and /dev/ttyUSBn can share.
            SerialConfig(
                config.port_identity,
                config.baudrate,
                config.parity,
                config.stopbits,
                config.read_timeout_s,
                config.write_timeout_s,
                config.rs485_mode,
            ),
            late_response_guard_s,
            gap,
            None if serial_factory is None else id(serial_factory),
            bus_acquire_timeout_s,
        )

        def on_timeout(error: Exception) -> None:
            self._record_error(error, faulted=False)

        def create(on_bus_error: Callable[[Exception], None]) -> _RTUDispatcher:
            return _RTUDispatcher(
                config,
                open_serial if serial_factory is None else serial_factory,
                inter_frame_s=gap,
                late_response_guard_s=late_response_guard_s,
                on_bus_error=on_bus_error,
                on_timeout=on_timeout,
                bus_acquire_timeout_s=bus_acquire_timeout_s,
                timing=timing,
            )

        super().__init__(
            create,
            lambda response: response.route_key,
            data_size_of=lambda message: (
                len(encode_request(message))
                if isinstance(message, ModbusRequest)
                else len(message.frame)
            ),
        )

    @property
    def pool_key(self) -> ModbusRTUTransportKey:
        return self._key
