"""Validated lifecycle and SDK-owned polling configuration."""

from __future__ import annotations

import math
from dataclasses import dataclass, fields

from .enums import AngleFeedbackPolicy, TransportKind
from .errors import ValidationError


def _positive_number(name: str, value: object) -> None:
    if (
        isinstance(value, bool)
        or not isinstance(value, (int, float))
        or not math.isfinite(value)
        or value <= 0
    ):
        raise ValidationError(f"{name} must be finite and positive")


@dataclass(frozen=True, slots=True)
class PollingPlan:
    """Requested feedback rates; zero disables a channel completely.

    ``force_hz`` polls all available descriptor-based tactile fields through
    their shared query. Independent legacy streams retain the fn/fns default.
    Explicit field rates still validate support; shared queries use the maximum
    requested rate. Zero field rates do not exclude fields from ``force_hz``.

    ``angle_feedback`` controls whether the angle rate is fulfilled by active
    queries, verified angle-command feedback, or an adaptive combination. It
    never causes the SDK to repeat a motion target on the user's behalf.
    """

    angles_hz: float = 0.0
    speeds_hz: float = 0.0
    force_hz: float = 0.0
    temperature_hz: float = 0.0
    current_hz: float = 0.0
    faults_hz: float = 0.0
    torques_hz: float = 0.0
    voltage_hz: float = 0.0
    angle_feedback: AngleFeedbackPolicy = AngleFeedbackPolicy.ADAPTIVE
    force_fn_hz: float = 0.0
    force_fns_hz: float = 0.0
    force_ft_hz: float = 0.0
    force_fts_hz: float = 0.0
    force_fd_hz: float = 0.0
    force_fds_hz: float = 0.0
    force_px_hz: float = 0.0
    force_xyz_hz: float = 0.0
    force_xs_hz: float = 0.0
    force_ys_hz: float = 0.0
    force_zs_hz: float = 0.0
    force_t_hz: float = 0.0
    force_x_hz: float = 0.0
    force_y_hz: float = 0.0
    force_z_hz: float = 0.0

    def __post_init__(self) -> None:
        for item in fields(self):
            if not item.name.endswith("_hz"):
                continue
            value = getattr(self, item.name)
            if (
                isinstance(value, bool)
                or not isinstance(value, (int, float))
                or not math.isfinite(value)
                or value < 0
            ):
                raise ValidationError(f"{item.name} must be finite and non-negative")
        if not isinstance(self.angle_feedback, AngleFeedbackPolicy):
            raise ValidationError("angle_feedback must be AngleFeedbackPolicy")
        if self.force_hz > 0 and (self.force_fn_hz > 0 or self.force_fns_hz > 0):
            raise ValidationError(
                "force_hz cannot be combined with positive force_fn_hz or force_fns_hz"
            )

    def enabled_rates(self) -> tuple[tuple[str, float], ...]:
        """Return enabled channels in stable scheduler order."""

        return tuple(
            (item.name.removesuffix("_hz"), float(getattr(self, item.name)))
            for item in fields(self)
            if item.name.endswith("_hz") and getattr(self, item.name) > 0
        )


@dataclass(frozen=True, slots=True)
class DeviceConfig:
    """Runtime limits, HOP endpoint parameters and recovery policy for one hand.

    ``hop_request_id`` selects a host-side standard HOP endpoint. ``hop_brs``
    defaults off and sets outgoing FD frame BRS; neither field writes device
    registers. ``hop_transport`` selects L6/O6/O30/A30 HOP over classic CAN or
    CAN FD (default); it does not switch device or adapter mode. A30 requires
    an explicit ``hop_request_id``; no side-based ID default is assumed.
    ``o30_request_id`` is retained as a compatible O30-only alias.

    ``o30_tactile_batch_reads`` enables one read per YuanChu (241-byte) or HWK
    (78-byte) finger on O30 CAN FD. Set false before opening to use legacy
    61-byte read requests. Responses still arrive in at most 61-byte fragments.
    Other sensor layouts, models and classic CAN keep their original framing.

    ``identity_timeout_s`` bounds each identity response stage after its request
    batch has been sent, including every stage of L30/O30 identity chains.
    ``transaction_timeout_s=None`` keeps ordinary protocol response windows;
    a positive value overrides each response stage of reads and commands.
    ``recovery_timeout_s`` limits one recovery cycle independently of each
    caller's wait timeout; blocking transport calls are checked on return.
    Recovery retries only initialization response timeouts, up to
    ``recovery_max_attempts`` attempts (including the first). The retry quiet
    interval is at least ``recovery_retry_delay_s`` and the failed response/guard
    windows, and restarts on incoming frames from this endpoint.

    ``modbus_slave_id`` selects the explicitly configured RTU slave (1..247).
    ``modbus_matrix_size=None`` preserves device-reported tactile dimensions;
    a tuple requests rows/columns through the L20 sensor configuration.
    L6/O6 do not document size configuration and reject a non-None value.
    These options require ``protocol='modbus_rtu'``. ``command_rate_hz`` has the
    same default for every protocol; for RS485, explicitly start with 20.
    This is an admission limit, not a background sender or a hardware rating.
    """

    command_rate_hz: float = 250.0
    discrete_queue_capacity: int = 16
    mailbox_capacity: int = 256
    route_queue_capacity: int = 256
    identity_timeout_s: float = 0.2
    transaction_timeout_s: float | None = None
    shutdown_timeout_s: float = 2.0
    auto_reconnect: bool = False
    reconnect_initial_delay_s: float = 0.1
    reconnect_max_delay_s: float = 2.0
    o30_request_id: int | None = None
    recovery_timeout_s: float = 5.0
    recovery_max_attempts: int = 3
    recovery_retry_delay_s: float = 0.2
    hop_request_id: int | None = None
    hop_brs: bool = False
    hop_transport: TransportKind = TransportKind.CAN_FD
    o30_tactile_batch_reads: bool = True
    modbus_slave_id: int = 1
    modbus_matrix_size: tuple[int, int] | None = None

    def __post_init__(self) -> None:
        if (
            type(self.modbus_slave_id) is not int
            or not 1 <= self.modbus_slave_id <= 247
        ):
            raise ValidationError("modbus_slave_id must be within 1..247")
        size = self.modbus_matrix_size
        if size is not None and (
            not isinstance(size, tuple)
            or len(size) != 2
            or any(type(value) is not int or not 1 <= value <= 15 for value in size)
            or size[0] * size[1] > 96
        ):
            raise ValidationError(
                "modbus_matrix_size must be (rows, columns) within 1..15, at most 96 cells"
            )
        if type(self.o30_tactile_batch_reads) is not bool:
            raise ValidationError("o30_tactile_batch_reads must be bool")
        if self.hop_transport not in (
            TransportKind.CAN,
            TransportKind.CAN_FD,
        ) or not isinstance(self.hop_transport, TransportKind):
            raise ValidationError("hop_transport must be TransportKind.CAN or CAN_FD")
        if self.hop_transport is TransportKind.CAN and self.hop_brs:
            raise ValidationError("classic HOP CAN cannot enable BRS")
        if self.hop_request_id is not None and (
            type(self.hop_request_id) is not int
            or not 0 <= self.hop_request_id <= 0x3FE
        ):
            raise ValidationError("hop_request_id must be within 0x000..0x3FE or None")
        if type(self.hop_brs) is not bool:
            raise ValidationError("hop_brs must be bool")
        if (
            self.hop_request_id is not None
            and self.o30_request_id is not None
            and self.hop_request_id != self.o30_request_id
        ):
            raise ValidationError("hop_request_id disagrees with o30_request_id")
        if self.o30_request_id is not None and (
            type(self.o30_request_id) is not int
            or not 0 <= self.o30_request_id <= 0x3FE
        ):
            raise ValidationError("o30_request_id must be within 0x000..0x3FE or None")
        for name in (
            "discrete_queue_capacity",
            "mailbox_capacity",
            "route_queue_capacity",
            "recovery_max_attempts",
        ):
            value = getattr(self, name)
            if type(value) is not int or value <= 0:
                raise ValidationError(f"{name} must be a positive int")
        for name in (
            "command_rate_hz",
            "identity_timeout_s",
            "shutdown_timeout_s",
            "reconnect_initial_delay_s",
            "reconnect_max_delay_s",
            "recovery_timeout_s",
            "recovery_retry_delay_s",
        ):
            _positive_number(name, getattr(self, name))
        if self.transaction_timeout_s is not None:
            _positive_number("transaction_timeout_s", self.transaction_timeout_s)
        if not isinstance(self.auto_reconnect, bool):
            raise ValidationError("auto_reconnect must be bool")
        if self.reconnect_initial_delay_s > self.reconnect_max_delay_s:
            raise ValidationError(
                "reconnect_initial_delay_s must not exceed reconnect_max_delay_s"
            )


__all__ = ["DeviceConfig", "PollingPlan"]
