"""Threaded CANFD message dispatcher."""

import logging
import queue
import threading
import time
from collections.abc import Callable, Iterator
from contextlib import contextmanager
from dataclasses import dataclass
from pathlib import Path

from linkerbot_transport._worker import WorkerThread
from linkerbot_transport.contracts import _MAX_SEND_BATCH_FRAMES
from linkerbot_transport.errors import (
    ClosedError,
    ErrorCode,
    LinkerbotError,
    QueueFullError,
    TimeoutError,
    TransportError,
    ValidationError,
    normalize_error,
)
from linkerbot_transport.receipts import SendReceipt, _ReceiptTracker

from .ctypes_backend import CANFDInterface
from .types import CANFDBackend, CANFDConfigOptions, CANFDMessage

DEFAULT_MAX_CONSECUTIVE_ERRORS = 10
RECEIVE_BATCH_SIZE = 64
RECEIVE_TIMEOUT_MS = 10
SEND_QUEUE_GET_TIMEOUT_S = 0.01
THREAD_JOIN_TIMEOUT_S = 1.0
# Tight error backoff: a transient USB hiccup should recover in milliseconds,
# not pause the whole bus for seconds. Previously 0.1/1.0 made a single USB
# stutter cascade into ~5.5 s of bus silence before the dispatcher gave up.
ERROR_BACKOFF_BASE_S = 0.005
ERROR_BACKOFF_MAX_S = 0.05


CANFDSendReceipt = SendReceipt


@dataclass(frozen=True, slots=True)
class _QueuedSend:
    message: CANFDMessage
    receipt: CANFDSendReceipt


class _ImmediateDispatchState:
    __slots__ = ("claim_dispatch", "claim_result", "mark_dispatched", "marked")

    def __init__(
        self,
        claim_dispatch: Callable[[], bool],
        mark_dispatched: Callable[[], None],
    ) -> None:
        self.claim_dispatch = claim_dispatch
        self.claim_result: bool | None = None
        self.mark_dispatched = mark_dispatched
        self.marked = False


class CANFDMessageDispatcher:
    """Thread-safe CANFD dispatcher with publish-subscribe message routing."""

    SEND_QUEUE_SIZE = 2000
    # Default off: the vendor USB stack already paces transmits, and any
    # positive interval ends up sleeping the send thread. Subclasses or callers
    # that want explicit pacing can override this class attribute. The old
    # 300 us CPU busy-wait has been removed entirely.
    SEND_INTERVAL_S = 0.0
    # Maximum frames coalesced into a single vendor call when the backend
    # exposes ``send_batch``. 32 leaves substantial headroom under the
    # vendor's 100-frame ceiling while keeping per-batch latency bounded.
    # Override on a subclass if a workload needs different latency/throughput
    # tradeoffs.
    SEND_BATCH_MAX = 32

    def __init__(
        self,
        device_index: int = 0,
        channel_index: int = 0,
        library_path: str | Path | None = None,
        config: CANFDConfigOptions | None = None,
        on_bus_error: Callable[[Exception], None] | None = None,
        max_consecutive_errors: int = DEFAULT_MAX_CONSECUTIVE_ERRORS,
        interface: CANFDBackend | None = None,
        *,
        start_send_worker: bool = True,
    ) -> None:
        """Initialize dispatcher threads for one CANFD interface.

        ``interface`` accepts any object satisfying ``CANFDBackend`` (the
        ctypes ``CANFDInterface`` and the new SocketCAN FD backend both do).
        When omitted, the dispatcher constructs a vendor ``CANFDInterface``
        using ``device_index`` / ``channel_index`` / ``library_path`` / ``config``,
        preserving the original behaviour.

        ``start_send_worker=False`` leaves the queue worker unstarted until the
        first queued ``send()``. Synchronous ``send_now()`` needs no TX worker.
        """
        if (
            not isinstance(max_consecutive_errors, int)
            or isinstance(max_consecutive_errors, bool)
            or max_consecutive_errors <= 0
        ):
            raise ValidationError("max_consecutive_errors must be a positive int")
        if not isinstance(start_send_worker, bool):
            raise ValidationError("start_send_worker must be bool")

        self._interface: CANFDBackend = (
            interface
            if interface is not None
            else CANFDInterface(
                device_index=device_index,
                channel_index=channel_index,
                library_path=library_path,
                config=config,
            )
        )
        self._subscribers: list[Callable[[CANFDMessage], None]] = []
        # subscribe_filter targets are only invoked when their predicate
        # returns True. Predicates are still scanned linearly, but unrelated
        # clients avoid the more expensive frame parsing and callback path.
        self._filtered_subscribers: list[
            tuple[
                Callable[[CANFDMessage], bool],
                Callable[[CANFDMessage], None],
            ]
        ] = []
        self._subscribers_lock = threading.Lock()
        self._running = True
        self._logger = logging.getLogger(f"{__name__}.{self.__class__.__name__}")
        self._send_queue: queue.Queue[_QueuedSend | None] = queue.Queue(
            maxsize=self.SEND_QUEUE_SIZE
        )
        self._receipts = _ReceiptTracker()
        self._on_bus_error = on_bus_error
        self._max_consecutive_errors = max_consecutive_errors
        self._bus_error: Exception | None = None
        self._error_reported = False
        self._error_lock = threading.Lock()
        self._close_lock = threading.Lock()
        self._interface_closed = False
        self._transmit_lock = threading.Lock()
        self._consecutive_send_errors = 0
        self._immediate_dispatch = threading.local()
        self._recv_thread = WorkerThread(
            target=self._recv_loop, daemon=True, name="CANFDMessageDispatcher.recv_loop"
        )
        self._send_thread = WorkerThread(
            target=self._send_loop, daemon=True, name="CANFDMessageDispatcher.send_loop"
        )
        try:
            self._recv_thread.start()
            if start_send_worker:
                self._send_thread.start()
        except BaseException as error:
            try:
                CANFDMessageDispatcher.stop(self)
            except BaseException as cleanup_error:
                self._logger.exception(
                    "CAN FD startup rollback failed; cleanup must retry"
                )
                setattr(error, "_failed_dispatcher", self)
                if isinstance(error, Exception) and not isinstance(
                    cleanup_error, Exception
                ):
                    setattr(cleanup_error, "_failed_dispatcher", self)
                    raise cleanup_error from error
            raise

    @property
    def bus_errors(self) -> int | None:
        return getattr(self._interface, "bus_errors", None) if self._running else None

    @property
    def interface(self) -> CANFDBackend:
        """CANFD backend this dispatcher is bound to."""
        return self._interface

    def _handle_bus_error(self, error: Exception) -> None:
        with self._error_lock:
            if not self._set_bus_error_locked(error):
                return
        self._notify_bus_error(error)

    def _set_bus_error_locked(self, error: Exception) -> bool:
        if self._error_reported:
            return False
        self._error_reported = True
        self._running = False
        self._bus_error = error
        return True

    def _notify_bus_error(self, error: Exception) -> None:
        self._receipts.fail_all(_send_error(error, "CANFD bus unavailable"))
        self._logger.error(f"CANFD bus fatal error, stopping dispatcher: {error}")
        if self._on_bus_error is not None:
            try:
                self._on_bus_error(error)
            except Exception as callback_error:
                self._logger.error(f"Error in on_bus_error callback: {callback_error}")

    def _recv_loop(self) -> None:
        consecutive_errors = 0
        while self._is_running():
            try:
                messages = self._interface.receive(
                    max_frames=RECEIVE_BATCH_SIZE,
                    timeout_ms=RECEIVE_TIMEOUT_MS,
                )
                consecutive_errors = 0
                for message in messages:
                    if not self._is_running():
                        return
                    self._dispatch(message)
            except Exception as error:
                if not self._is_running():
                    return
                consecutive_errors += 1
                if consecutive_errors >= self._max_consecutive_errors:
                    self._logger.error(
                        "CANFD receive failed after %d consecutive errors: %s",
                        consecutive_errors,
                        error,
                    )
                    self._handle_bus_error(error)
                    return
                self._logger.warning(
                    "CANFD receive error (%d/%d): %s",
                    consecutive_errors,
                    self._max_consecutive_errors,
                    error,
                )
                time.sleep(_error_backoff_s(consecutive_errors))

    def _dispatch(self, message: CANFDMessage) -> None:
        with self._subscribers_lock:
            subscribers = self._subscribers[:]
            filtered = self._filtered_subscribers[:]
        for callback in subscribers:
            if not self._is_running():
                return
            try:
                callback(message)
            except Exception as error:
                self._logger.error("Error in callback: %s", error)
        for predicate, callback in filtered:
            if not self._is_running():
                return
            try:
                if predicate(message) and self._is_running():
                    callback(message)
            except Exception as error:
                self._logger.error("Error in filtered callback: %s", error)

    def subscribe(self, callback: Callable[[CANFDMessage], None]) -> None:
        """Register a callback to receive every CANFD message.

        Equivalent to ``subscribe_filter(lambda _: True, callback)`` but
        skips the per-message predicate call.
        """
        with self._subscribers_lock:
            if callback not in self._subscribers:
                self._subscribers.append(callback)

    def subscribe_filter(
        self,
        predicate: Callable[[CANFDMessage], bool],
        callback: Callable[[CANFDMessage], None],
    ) -> None:
        """Register a callback gated by a per-message predicate.

        ``callback`` is invoked only when ``predicate(message)`` returns
        ``True``. Predicates are evaluated by the receive thread, so they
        must be cheap and non-blocking. The L30 client uses this to filter
        by ``(dst_id, src_id)`` before doing the full frame parse.
        """
        with self._subscribers_lock:
            entry = (predicate, callback)
            if entry not in self._filtered_subscribers:
                self._filtered_subscribers.append(entry)

    def unsubscribe(self, callback: Callable[[CANFDMessage], None]) -> None:
        """Unregister a CANFD message callback (either plain or filtered)."""
        with self._subscribers_lock:
            if callback in self._subscribers:
                self._subscribers.remove(callback)
            self._filtered_subscribers = [
                (predicate, existing)
                for predicate, existing in self._filtered_subscribers
                if existing != callback
            ]

    def _send_loop(self) -> None:
        consecutive_errors = 0
        # Detect the optional batch path once; backends that don't implement
        # send_batch fall back to per-frame send transparently.
        send_batch = getattr(self._interface, "send_batch", None)
        while self._is_running():
            try:
                first = self._send_queue.get(timeout=SEND_QUEUE_GET_TIMEOUT_S)
            except queue.Empty:
                continue
            if first is None:
                return
            # Opportunistic batching: drain whatever frames are already queued
            # up to SEND_BATCH_MAX, but never block — if there's only one
            # frame ready, send it immediately rather than introducing latency
            # by waiting for more.
            batch: list[_QueuedSend] = [first]
            if send_batch is not None and self.SEND_BATCH_MAX > 1:
                while len(batch) < self.SEND_BATCH_MAX:
                    try:
                        following = self._send_queue.get_nowait()
                    except queue.Empty:
                        break
                    if following is None:
                        break
                    batch.append(following)
            try:
                if send_batch is not None and len(batch) > 1:
                    self._transmit(
                        lambda: send_batch([queued.message for queued in batch]),
                        "CANFD background send failed",
                        receipts=tuple(queued.receipt for queued in batch),
                    )
                else:
                    # Either backend lacks batch support, or only one frame
                    # was ready — both paths fall through to per-frame send.
                    self._transmit(
                        lambda: self._interface.send(first.message),
                        "CANFD background send failed",
                        receipts=tuple(queued.receipt for queued in batch),
                    )
                consecutive_errors = 0
                self._receipts.succeed_many(tuple(queued.receipt for queued in batch))
                # Optional pacing; default 0 means rely entirely on the vendor
                # USB stack. A previous version
                # spun `while time.monotonic() < deadline: pass` here which
                # pegged one CPU core and capped throughput at ~3300 frames/s.
                if self.SEND_INTERVAL_S > 0:
                    time.sleep(self.SEND_INTERVAL_S)
            except Exception as error:
                send_error = _send_error(error, "CANFD background send failed")
                for queued in batch:
                    self._receipts.fail(queued.receipt, send_error)
                if not self._is_running():
                    return
                consecutive_errors += 1
                # This local count controls queue backoff only. The failure
                # threshold is shared with synchronous sends in _transmit.
                time.sleep(_error_backoff_s(consecutive_errors))

    def send(self, message: CANFDMessage) -> CANFDSendReceipt:
        """Enqueue a frame and return its physical-transmission receipt.

        Enqueue success does not imply that the backend accepted the frame.
        Call ``receipt.result(timeout=...)`` to observe the background result.
        A failed batch marks every receipt in that batch as failed because the
        backend cannot report which frames, if any, reached the bus.
        """
        state: _ImmediateDispatchState | None = getattr(
            self._immediate_dispatch, "state", None
        )
        if state is not None:
            if state.claim_result is None:
                state.claim_result = state.claim_dispatch()
            if not state.claim_result:
                return CANFDSendReceipt.failed(
                    ClosedError("send was not claimed before dispatch")
                )
            self.send_now(message)
            if not state.marked:
                state.mark_dispatched()
                state.marked = True
            return _completed_receipt()
        if self._send_thread.ident is None:
            self._ensure_send_worker()
        receipt = CANFDSendReceipt()
        with self._error_lock:
            self._raise_if_cannot_send_locked()
            self._receipts.register(receipt)
            try:
                self._send_queue.put_nowait(_QueuedSend(message, receipt))
            except queue.Full as error:
                self._receipts.discard(receipt)
                raise QueueFullError(
                    "CAN FD send queue is full", cause=error
                ) from error
            except BaseException:
                self._receipts.discard(receipt)
                raise
        return receipt

    def _ensure_send_worker(self) -> None:
        failure: Exception | None = None
        try:
            with self._error_lock:
                self._raise_if_cannot_send_locked()
                if self._send_thread.ident is None:
                    try:
                        self._send_thread.start()
                    except BaseException as error:
                        # start() can be interrupted after spawning an OS thread
                        # but before bootstrap assigns ident (Python 3.10/3.11).
                        # Stop this dispatcher before allowing another caller in;
                        # never retry start() on the same uncertain Thread.
                        failure = _send_error(error, "CANFD send worker startup failed")
                        self._set_bus_error_locked(failure)
                        raise
        except BaseException as error:
            if failure is not None:
                try:
                    self._notify_bus_error(failure)
                except BaseException as notification_error:
                    if isinstance(error, Exception) and not isinstance(
                        notification_error, Exception
                    ):
                        raise notification_error from error
            raise

    def send_now(self, message: CANFDMessage) -> None:
        """Synchronously send a frame for lifecycle-aware command scheduling."""
        self._transmit(lambda: self._interface.send(message), "CANFD send failed")

    def send_batch_now(
        self,
        messages: tuple[CANFDMessage, ...],
        *,
        on_progress: Callable[[int], None],
    ) -> None:
        """Send one bounded block and publish its confirmed prefix outside locks.

        Failed native blocks have unknown physical results and are never
        retried. Backends without native batching retain per-frame progress.
        """

        if not 1 <= len(messages) <= _MAX_SEND_BATCH_FRAMES:
            raise ValidationError(
                f"a synchronous batch must contain 1..{_MAX_SEND_BATCH_FRAMES} frames"
            )
        if not callable(on_progress):
            raise ValidationError("on_progress must be callable")
        send_batch = getattr(self._interface, "send_batch", None)
        if len(messages) > 1 and callable(send_batch):
            self._transmit(
                lambda: send_batch(list(messages)), "CANFD batch send failed"
            )
            on_progress(len(messages))
        else:
            for count, message in enumerate(messages, 1):
                self.send_now(message)
                on_progress(count)

    def _transmit(
        self,
        send: Callable[[], None],
        operation: str,
        *,
        receipts: tuple[CANFDSendReceipt, ...] = (),
    ) -> None:
        fatal_error = None
        try:
            with self._transmit_lock:
                with self._error_lock:
                    self._raise_if_cannot_send_locked()
                    for receipt in receipts:
                        if not receipt._claim():
                            raise ClosedError(
                                "queued send completed before transport claim"
                            )
                try:
                    send()
                except Exception as error:
                    classified = _send_error(error, operation)
                    if classified.code in (ErrorCode.TRANSPORT, ErrorCode.TIMEOUT):
                        self._consecutive_send_errors += 1
                        self._logger.warning(
                            "CANFD send error (%d/%d): %s",
                            self._consecutive_send_errors,
                            self._max_consecutive_errors,
                            classified,
                        )
                        if (
                            self._consecutive_send_errors
                            >= self._max_consecutive_errors
                        ):
                            with self._error_lock:
                                if self._set_bus_error_locked(classified):
                                    fatal_error = classified
                    if classified is error:
                        raise
                    raise classified from error
                else:
                    self._consecutive_send_errors = 0
        finally:
            if fatal_error is not None:
                self._notify_bus_error(fatal_error)

    @contextmanager
    def immediate_dispatch(
        self,
        claim_dispatch: Callable[[], bool],
        mark_dispatched: Callable[[], None],
    ) -> Iterator[None]:
        """Make sends synchronous for the current thread and command scope."""
        if not callable(claim_dispatch):
            raise ValidationError("claim_dispatch must be callable")
        if not callable(mark_dispatched):
            raise ValidationError("mark_dispatched must be callable")
        previous = getattr(self._immediate_dispatch, "state", None)
        self._immediate_dispatch.state = _ImmediateDispatchState(
            claim_dispatch, mark_dispatched
        )
        try:
            yield
        finally:
            if previous is None:
                del self._immediate_dispatch.state
            else:
                self._immediate_dispatch.state = previous

    def stop(self) -> None:
        """Stop dispatcher threads and close the CANFD interface.

        Shutdown ordering honours the interface's close contract while keeping
        worker waits bounded:

        1. Reject new sends and clear subscribers.
        2. Give both workers a bounded opportunity to exit normally.
        3. Boundedly drain synchronous transmit activity. If it becomes idle,
           close while holding the transmit lock; otherwise close the interface
           without that lock. Backends may interrupt pending I/O; the native
           backend instead times out safely if its I/O cannot drain.
        4. Perform a second bounded worker join and drain synchronous sends.

        If ``stop()`` is invoked from inside a dispatcher-managed callback,
        the calling thread is skipped to avoid join-self deadlock.

        Raises:
            RuntimeError: If worker or transmit activity survives interface close.
            LinkerbotError: If the backend reports a classified close failure.
        """
        with self._error_lock:
            self._error_reported = True
            self._running = False
        if (
            self._send_thread.ident is not None
            and not self._send_thread.exited.is_set()
        ):
            try:
                # Wake an idle sender instead of waiting for its queue timeout.
                self._send_queue.put_nowait(None)
            except queue.Full:
                # A full queue already makes get() runnable.
                pass
        self._receipts.fail_all(
            ClosedError("CANFD dispatcher stopped before queued send completed")
        )
        with self._subscribers_lock:
            self._subscribers.clear()
            self._filtered_subscribers.clear()
        current = threading.current_thread()
        running_threads = self._join_worker_threads(current)
        if running_threads:
            self._logger.warning(
                "CANFD worker threads did not stop before interface close: %s",
                ", ".join(thread.name for thread in running_threads),
            )

        close_error = self._close_interface_after_transmit_drain()
        running_threads = self._join_worker_threads(current)
        transmit_idle = self._wait_for_transmit_idle()
        # Preserve classified backend failures (especially a close timeout)
        # instead of hiding them behind the still-running worker symptom.
        if close_error is not None:
            raise close_error
        if running_threads:
            names = ", ".join(thread.name for thread in running_threads)
            raise RuntimeError(
                f"CANFD worker threads did not stop after interface close: {names}"
            )
        if not transmit_idle:
            raise RuntimeError("CANFD transmit did not stop after interface close")

    def _is_running(self) -> bool:
        with self._error_lock:
            return self._running

    def _raise_if_cannot_send_locked(self) -> None:
        if self._bus_error is not None:
            raise TransportError(f"CANFD bus unavailable: {self._bus_error}")
        if not self._running:
            raise RuntimeError("Cannot send on a stopped CANFDMessageDispatcher")

    def _join_worker_threads(self, current: threading.Thread) -> list[threading.Thread]:
        running_threads: list[threading.Thread] = []
        for thread in (self._send_thread, self._recv_thread):
            if thread is current or thread.ident is None:
                continue
            if not thread.wait_exited(timeout=THREAD_JOIN_TIMEOUT_S):
                running_threads.append(thread)
        return running_threads

    def _close_interface(self) -> LinkerbotError | None:
        if not self._close_lock.acquire(timeout=THREAD_JOIN_TIMEOUT_S):
            return TimeoutError(
                "CANFD interface close timed out waiting for another close attempt; "
                "cleanup ownership retained, retry stop()"
            )
        try:
            if self._interface_closed:
                return None
            try:
                self._interface.close()
            except LinkerbotError as error:
                return error
            except Exception as error:
                return TransportError(
                    f"CANFD interface close failed: {error}", cause=error
                )
            self._interface_closed = True
            return None
        finally:
            self._close_lock.release()

    def _close_interface_after_transmit_drain(self) -> LinkerbotError | None:
        transmit_idle = self._transmit_lock.acquire(timeout=THREAD_JOIN_TIMEOUT_S)
        if not transmit_idle:
            self._logger.warning(
                "CANFD transmit did not stop before interface close; "
                "requesting backend shutdown"
            )
            return self._close_interface()
        try:
            return self._close_interface()
        finally:
            self._transmit_lock.release()

    def _wait_for_transmit_idle(self) -> bool:
        acquired = self._transmit_lock.acquire(timeout=THREAD_JOIN_TIMEOUT_S)
        if acquired:
            self._transmit_lock.release()
        return acquired

    def __enter__(self) -> "CANFDMessageDispatcher":
        """Enter the context manager."""
        return self

    def __exit__(self, exc_type, exc_val, exc_tb) -> None:
        """Exit the context manager and stop the dispatcher."""
        self.stop()


def _error_backoff_s(consecutive_errors: int) -> float:
    return min(ERROR_BACKOFF_BASE_S * consecutive_errors, ERROR_BACKOFF_MAX_S)


def _completed_receipt() -> CANFDSendReceipt:
    return CANFDSendReceipt.completed()


def _send_error(error: BaseException, operation: str) -> LinkerbotError:
    if isinstance(error, LinkerbotError):
        return error
    if isinstance(error, (ValueError, TypeError)):
        return ValidationError(f"{operation}: {error}", cause=error)
    classified = normalize_error(error)
    return type(classified)(f"{operation}: {error}", cause=error)
