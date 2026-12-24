"""Nonblocking kernel CAN statistics, serviced by the existing receive worker."""

from __future__ import annotations

import socket
import struct
import sys
import threading
import time
from collections.abc import Iterator

_HEADER = struct.Struct("=IHHII")
_LINK = struct.Struct("=BBHiII")
_ATTRIBUTE = struct.Struct("=HH")
_INTERVAL_S = 1.0
_TIMEOUT_S = 0.5


def _attributes(data: bytes) -> Iterator[tuple[int, bytes]]:
    offset = 0
    while offset + 4 <= len(data):
        length, kind = _ATTRIBUTE.unpack_from(data, offset)
        if length < 4 or offset + length > len(data):
            return
        yield kind & 0x3FFF, data[offset + 4 : offset + length]
        offset += (length + 3) & ~3


def _response(data: bytes, sequence: int, ifindex: int) -> tuple[bool, int | None]:
    """Decode RTM_NEWLINK / IFLA_LINKINFO / IFLA_INFO_XSTATS only."""
    offset = 0
    while offset + _HEADER.size <= len(data):
        length, kind, _, seq, _ = _HEADER.unpack_from(data, offset)
        if length < _HEADER.size or offset + length > len(data):
            break
        payload = data[offset + _HEADER.size : offset + length]
        offset += (length + 3) & ~3
        if seq != sequence:
            continue
        if kind == 2:  # NLMSG_ERROR, including an acknowledgement without data
            return True, None
        if kind != 16 or len(payload) < _LINK.size:  # RTM_NEWLINK
            continue
        if _LINK.unpack_from(payload)[3] != ifindex:
            continue
        for attr, value in _attributes(payload[_LINK.size :]):
            if attr != 18:  # IFLA_LINKINFO
                continue
            info = dict(_attributes(value))
            stats = info.get(3, b"")  # IFLA_INFO_XSTATS: struct can_device_stats
            if info.get(1, b"").rstrip(b"\0") == b"can" and len(stats) >= 24:
                return True, struct.unpack_from("=I", stats, 0)[0]
        return True, None
    return False, None


class SocketCANStatistics:
    """Cache driver-reported bus_error; None means unavailable, never zero.

    The counter belongs to the kernel interface lifetime and can reset when
    that interface is recreated/reset. TEC/REC are deliberately not summed.
    """

    def __init__(self, channel: str) -> None:
        self._channel = channel
        self._lock = threading.Lock()
        self._socket: socket.socket | None = None
        self._value: int | None = None
        self._next_request = 0.0
        self._pending_at: float | None = None
        self._sequence = 0
        self._ifindex = 0
        try:
            sock = socket.socket(
                socket.AF_NETLINK, socket.SOCK_RAW, socket.NETLINK_ROUTE
            )
            self._socket = sock
            sock.setblocking(False)
            sock.bind((0, 0))
        except OSError:
            self.close()
        except BaseException:
            self.close()
            raise

    @property
    def bus_errors(self) -> int | None:
        return self._value

    def poll(self) -> None:
        with self._lock:
            sock = self._socket
            if sock is None:
                return
            now = time.monotonic()
            try:
                if self._pending_at is not None:
                    for _ in range(8):
                        try:
                            data, sender = sock.recvfrom(65536)
                        except BlockingIOError:
                            break
                        if sender[0] != 0:
                            continue
                        matched, value = _response(data, self._sequence, self._ifindex)
                        if matched:
                            self._value = value
                            self._pending_at = None
                            break
                    if (
                        self._pending_at is not None
                        and now - self._pending_at >= _TIMEOUT_S
                    ):
                        self._value = None
                        self._pending_at = None
                if self._pending_at is None and now >= self._next_request:
                    self._next_request = now + _INTERVAL_S
                    self._ifindex = socket.if_nametoindex(self._channel)
                    self._sequence = self._sequence % 0xFFFFFFFF + 1
                    payload = _LINK.pack(socket.AF_UNSPEC, 0, 0, self._ifindex, 0, 0)
                    request = _HEADER.pack(32, 18, 1, self._sequence, 0) + payload
                    sock.sendto(request, (0, 0))
                    self._pending_at = now
            except OSError:
                self._value = None
                self._pending_at = None
                self._next_request = now + _INTERVAL_S

    def close(self) -> None:
        with self._lock:
            if self._socket is not None:
                self._socket.close()
                self._socket = None
            self._value = None


def socketcan_statistics(interface: str, channel: str) -> SocketCANStatistics | None:
    if interface == "socketcan" and sys.platform == "linux":
        return SocketCANStatistics(channel)
    return None
