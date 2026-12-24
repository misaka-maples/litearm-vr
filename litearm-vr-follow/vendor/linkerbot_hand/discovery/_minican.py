"""Expose vendor MiniCAN frames through the classic CAN transport contract."""

from dataclasses import replace
from time import monotonic

import can

from linkerbot_transport.canfd import CANFDMessage
from linkerbot_transport.errors import TimeoutError, ValidationError


class ClassicMiniCAN:
    def __init__(self, transport):
        self._transport = transport

    def __getattr__(self, name):
        return getattr(self._transport, name)

    def send(self, message):
        if (
            not isinstance(message, can.Message)
            or message.is_fd
            or message.is_remote_frame
            or message.is_error_frame
        ):
            raise ValidationError("expected classic CAN data frame")
        return self._transport.send(
            CANFDMessage(
                arbitration_id=message.arbitration_id,
                is_extended_id=message.is_extended_id,
                data=bytes(message.data),
                frame_type=0,
            )
        )

    def subscribe_routes(self, *args, **kwargs):
        return _ClassicInbox(self._transport.subscribe_routes(*args, **kwargs))

    def subscribe_route(self, *args, **kwargs):
        return _ClassicInbox(self._transport.subscribe_route(*args, **kwargs))


class _ClassicInbox:
    def __init__(self, inbox):
        self._inbox = inbox

    def __getattr__(self, name):
        return getattr(self._inbox, name)

    @staticmethod
    def _convert(item):
        frame = item.message
        if frame.frame_type != 0 or len(frame.data) > 8:
            return None
        return replace(
            item,
            message=can.Message(
                arbitration_id=frame.arbitration_id,
                is_extended_id=frame.is_extended_id,
                data=frame.data,
                check=True,
            ),
        )

    def try_receive(self):
        while (item := self._inbox.try_receive()) is not None:
            if (classic := self._convert(item)) is not None:
                return classic
        return None

    def receive(self, *, timeout_s=None):
        deadline = None if timeout_s is None else monotonic() + timeout_s
        while True:
            remaining = None if deadline is None else max(0.0, deadline - monotonic())
            item = self._inbox.receive(timeout_s=remaining)
            if (classic := self._convert(item)) is not None:
                return classic
            if deadline is not None and monotonic() >= deadline:
                raise TimeoutError("classic CAN receive timed out")
