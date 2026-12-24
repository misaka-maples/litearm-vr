"""L30 fingertip fragments are 61 + 11 useful bytes in protocol order."""

from __future__ import annotations

from collections.abc import Callable

from ...api._readings import TactileMatrix
from ...api.errors import ProtocolError
from ...capabilities.types import TelemetrySemantic
from ..base import ResponseProgress, SamplePayload
from .framing import FINGERS


class TactileReader:
    """Publish one atomic five-finger sample only after every pair arrived."""

    def __init__(self, channels: tuple[str, ...]) -> None:
        self._channels = channels
        self._matrices: list[TactileMatrix] = []

    def consumer(self, index: int) -> Callable[[bytes, int], ResponseProgress]:
        first: tuple[int, bytes] | None = None

        def consume(payload: bytes, control: int) -> ResponseProgress:
            nonlocal first
            if index != len(self._matrices):
                raise ProtocolError("out-of-order L30 fingertip response")
            sequence = control & 3
            expected = 61 if sequence == 0 else 11
            if len(payload) != expected:
                raise ProtocolError("invalid L30 tactile fragment length")
            if sequence == 0:
                if first is not None and first != (control, payload):
                    raise ProtocolError("conflicting duplicate L30 tactile fragment")
                first = (control, payload)
                return ResponseProgress(matched=True)
            # Both nibbles advance by one: the rolling counter (including
            # wrap) and the fragment number in the same pair (4/5 or 8/9).
            if first is None or control != (first[0] + 0x11) & 0xFF:
                raise ProtocolError("nonconsecutive L30 tactile fragments")
            data = first[1] + payload
            self._matrices.append(
                TactileMatrix(
                    name=self._channels[index],
                    rows=12,
                    columns=6,
                    raw=tuple(
                        tuple(data[start : start + 6]) for start in range(0, 72, 6)
                    ),
                )
            )
            result = None
            if len(self._matrices) == len(FINGERS):
                result = SamplePayload(
                    semantic=TelemetrySemantic.FORCE,
                    tactile=tuple(self._matrices),
                )
            return ResponseProgress(matched=True, complete=True, result=result)

        return consume
