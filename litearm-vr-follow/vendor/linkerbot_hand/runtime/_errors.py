"""Single error-normalization boundary from transport to Hand API errors."""

from __future__ import annotations

import builtins
from collections.abc import Hashable

from linkerbot_transport import errors as transport_errors

from ..api import errors as hand_errors


def fresh_error(error: hand_errors.HandError) -> hand_errors.HandError:
    """Report a stored error without retaining the new caller's traceback.

    Bypass constructors because internal subclasses may require additional
    arguments; their existing attributes contain that validated context.
    """
    clone = type(error).__new__(type(error), *error.args)
    BaseException.__init__(clone, *error.args)
    clone.__dict__.update(error.__dict__)
    clone.__cause__ = error.__cause__
    clone.__suppress_context__ = error.__suppress_context__
    return clone


class ResponseTimeoutError(hand_errors.TimeoutError):
    """A dispatched protocol response expired, distinct from I/O or lifecycle."""

    def __init__(
        self,
        transaction_key: Hashable,
        *,
        response_timeout_s: float,
        late_response_guard_s: float,
    ) -> None:
        super().__init__(
            "protocol response did not complete before timeout "
            f"(stage={transaction_key!r}, window={response_timeout_s:g}s)"
        )
        self.response_timeout_s = response_timeout_s
        self.late_response_guard_s = late_response_guard_s


def as_hand_error(
    error: BaseException,
    *,
    operation: str,
    model: str,
    generation: int,
) -> hand_errors.HandError:
    """Classify an internal/transport failure once and retain its cause."""

    if isinstance(error, hand_errors.HandError):
        return error
    context = {
        "operation": operation,
        "model": model,
        "generation": generation,
        "cause": error,
    }
    if isinstance(error, transport_errors.LinkerbotError):
        error_type = {
            transport_errors.ErrorCode.VALIDATION: hand_errors.ValidationError,
            transport_errors.ErrorCode.UNSUPPORTED_OPERATION: hand_errors.UnsupportedOperationError,
            transport_errors.ErrorCode.DEVICE_NOT_READY: hand_errors.DeviceNotReadyError,
            transport_errors.ErrorCode.CLOSED: hand_errors.DeviceNotReadyError,
            transport_errors.ErrorCode.QUEUE_FULL: hand_errors.QueueFullError,
            transport_errors.ErrorCode.DEVICE_FAULT: hand_errors.DeviceFaultError,
            transport_errors.ErrorCode.TIMEOUT: hand_errors.TimeoutError,
            transport_errors.ErrorCode.TRANSPORT: hand_errors.TransportError,
        }.get(error.code, hand_errors.HandError)
        return error_type(str(error), **context)
    if isinstance(error, builtins.TimeoutError):
        return hand_errors.TimeoutError(str(error), **context)
    return hand_errors.HandError(str(error), **context)


__all__ = ["ResponseTimeoutError", "as_hand_error"]
