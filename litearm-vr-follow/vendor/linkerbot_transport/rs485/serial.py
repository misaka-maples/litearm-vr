"""Lazy pyserial backend; constructors never open a port or import pyserial."""

from __future__ import annotations

import math
import os
import re
from collections.abc import Callable
from dataclasses import dataclass
from typing import Protocol, cast

from ..errors import TransportError, ValidationError


def positive_seconds(value: object, name: str) -> None:
    if (
        isinstance(value, bool)
        or not isinstance(value, (int, float))
        or not math.isfinite(value)
        or value <= 0
    ):
        raise ValidationError(f"{name} must be finite and positive")


@dataclass(frozen=True, slots=True)
class RS485Mode:
    """Optional native RTS direction control; omit for auto-direction adapters."""

    rts_level_for_tx: bool = True
    rts_level_for_rx: bool = False
    delay_before_tx: float = 0.0
    delay_before_rx: float = 0.0

    def __post_init__(self) -> None:
        if (
            type(self.rts_level_for_tx) is not bool
            or type(self.rts_level_for_rx) is not bool
        ):
            raise ValidationError("RTS levels must be bool")
        for value in (self.delay_before_tx, self.delay_before_rx):
            if (
                isinstance(value, bool)
                or not isinstance(value, (int, float))
                or not math.isfinite(value)
                or value < 0
            ):
                raise ValidationError("RS485 direction delays must be non-negative")


@dataclass(frozen=True, slots=True)
class SerialConfig:
    """Physical serial settings, independent of slave address and device model."""

    port: str
    baudrate: int = 115200
    parity: str = "N"
    stopbits: int = 1
    read_timeout_s: float = 0.005
    write_timeout_s: float = 0.2
    rs485_mode: RS485Mode | None = None

    def __post_init__(self) -> None:
        if not isinstance(self.port, str) or not self.port.strip():
            raise ValidationError("port must be a non-empty str")
        if type(self.baudrate) is not int or self.baudrate <= 0:
            raise ValidationError("baudrate must be a positive int")
        if self.parity not in ("N", "E", "O"):
            raise ValidationError("parity must be N, E or O")
        if type(self.stopbits) is not int or self.stopbits not in (1, 2):
            raise ValidationError("stopbits must be 1 or 2")
        positive_seconds(self.read_timeout_s, "read_timeout_s")
        positive_seconds(self.write_timeout_s, "write_timeout_s")
        if self.rs485_mode is not None and not isinstance(self.rs485_mode, RS485Mode):
            raise ValidationError("rs485_mode must be RS485Mode or None")

    @property
    def port_identity(self) -> str:
        if os.name == "nt":
            port = self.port.upper().removeprefix("\\\\.\\")
            if re.fullmatch(r"COM[0-9]+", port):
                return port
        return os.path.normcase(os.path.realpath(self.port))


class SerialPort(Protocol):
    """Small serial I/O surface also implemented by offline test backends."""

    @property
    def in_waiting(self) -> int: ...

    def read(self, size: int = 1) -> bytes: ...

    def write(self, data: bytes) -> int: ...

    def reset_input_buffer(self) -> None: ...

    def close(self) -> None: ...


SerialFactory = Callable[[SerialConfig], SerialPort]


def open_serial(config: SerialConfig) -> SerialPort:
    try:
        import serial
        from serial.rs485 import RS485Settings
    except ImportError as error:
        raise TransportError(
            "RS485 requires pyserial; install linkerbot-transport[rs485]",
            cause=error,
        ) from error
    port = serial.Serial(
        port=config.port,
        baudrate=config.baudrate,
        bytesize=8,
        parity=config.parity,
        stopbits=config.stopbits,
        timeout=config.read_timeout_s,
        write_timeout=config.write_timeout_s,
        **({"exclusive": True} if os.name == "posix" else {}),
    )
    try:
        mode = config.rs485_mode
        if mode is not None:
            port.rs485_mode = RS485Settings(
                rts_level_for_tx=mode.rts_level_for_tx,
                rts_level_for_rx=mode.rts_level_for_rx,
                delay_before_tx=mode.delay_before_tx,
                delay_before_rx=mode.delay_before_rx,
            )
        port.reset_input_buffer()
        return cast(SerialPort, port)
    except BaseException as error:
        try:
            port.close()
        except BaseException:
            # Let a transport retain ownership if configuration and rollback
            # both fail; preserve the original configuration exception.
            setattr(error, "_failed_serial_port", port)
        raise
