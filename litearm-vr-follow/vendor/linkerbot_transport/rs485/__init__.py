"""Serial port configuration reusable by RS485 application protocols."""

from .serial import RS485Mode, SerialConfig, SerialFactory, SerialPort, open_serial

__all__ = ["RS485Mode", "SerialConfig", "SerialFactory", "SerialPort", "open_serial"]
