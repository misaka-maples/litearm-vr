#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""夹爪 SDK 与 `gripper_server` 之间的兼容层。

## 为什么有这一层

`gripper_server.py` 的 ~200Hz 控制环是按 litegrip-python **1.x** 的公开入口写的：
`LiteGrip.send_mit_frame` / `LiteGrip.poll` / `litegrip.teleop.rad_to_openness`。
仓库现在随包携带的 `test/device-validation-20261125` 分支（`vendor/litegrip`，
commit `e206ea6`）在 `4a28a4f` 删掉了遥操整块，并在重构里把这三样收了进去：

| 1.x 入口 | 本版 SDK |
| --- | --- |
| `LiteGrip.send_mit_frame(q, kp, kd, dq=0, tau=0)` | `_send_mit_frame`（私有） |
| `LiteGrip.poll(timeout_s=0)` | 只在 CAN 层：`LiteGrip._can.poll(...)` |
| `litegrip.teleop.rad_to_openness(rad, cfg)` | 随 `teleop.py` 一起删除 |
| `LiteGrip(mst_id=None)` | `mst_id` 必须是 `int` |

与其改 SDK（那是在维护一个 fork，下次 re-vendor 就丢），不如把**旧入口的形状**
补在这一层：SDK 整目录可以逐字节替换，控制环一行不用动。

- SDK 负责 CAN / 电机 / 标定 / 单帧发送；
- 本层只做「入口改名、参数形状对齐、两个换算函数」，不碰帧格式、标定与协议；
- `gripper_server.py` 只 import 本模块，不直接 import `litegrip`。

`rad_to_openness` / `travel_mm` / `_clamp01` 逐字取自 litegrip-python v1.3.1
（commit `b1d2cfe`）的 `src/litegrip/teleop.py`，算法与符号约定不变。

## SDK 从哪里加载

`LITEGRIP_SDK` 显式指定优先（桥的安装包用它指向 `sdk/litegrip-python/src`），
否则用随包的 `vendor/`。两者都探不到时才回落到当前解释器里已安装的 `litegrip`。
"""
from __future__ import annotations

import os
import sys

__all__ = [
    "LiteGrip",
    "LiteGripError",
    "rad_to_openness",
    "sdk_source_dir",
    "travel_mm",
]

_HERE = os.path.dirname(os.path.abspath(__file__))
_VENDOR_SDK = os.path.join(_HERE, "vendor")


def sdk_source_dir():
    """将要使用的 SDK 源码目录，或 `None`（交给已安装的包）。

    `LITEGRIP_SDK` 里没有 `litegrip/__init__.py` 时视为无效并继续找随包副本 ——
    坏路径不该换来一个 `ModuleNotFoundError`。
    """
    env = os.environ.get("LITEGRIP_SDK")
    if env and os.path.isfile(os.path.join(env, "litegrip", "__init__.py")):
        return env
    if os.path.isfile(os.path.join(_VENDOR_SDK, "litegrip", "__init__.py")):
        return _VENDOR_SDK
    return None


def _load_sdk():
    src = sdk_source_dir()
    if src is not None and src not in sys.path:
        # 放在最前面：随包的 SDK 要压过 site-packages 里可能存在的旧版。
        sys.path.insert(0, src)
    import litegrip  # noqa: PLC0415 - 路径就绪后才能导入

    return litegrip


_sdk = _load_sdk()
LiteGripError = _sdk.LiteGripError


# ── 1.x 的换算函数（逐字取自 v1.3.1 teleop.py） ─────────────────────────────
def travel_mm(cfg) -> float:
    """Full calibrated stroke in mm (``|open - closed| * rad_to_mm``)."""
    return abs(cfg.pos_open_rad - cfg.pos_closed_rad) * cfg.rad_to_mm


def rad_to_openness(position_rad: float, cfg) -> float:
    """Motor angle -> normalised opening in ``[0, 1]``.

    Uses the same sign convention as :meth:`LiteGrip.get_state`, so it is
    correct for both mountings (``cfg.close_sign`` carries the direction).
    """
    stroke = travel_mm(cfg)
    if stroke <= 0.0:
        return 0.0
    position_mm = ((cfg.pos_closed_rad - position_rad)
                   * cfg.close_sign * cfg.rad_to_mm)
    return _clamp01(position_mm / stroke)


def _clamp01(x: float) -> float:
    """Clamp to ``[0, 1]``.

    ⚠ **This does not sanitise NaN** — every comparison against NaN is false, so
    NaN passes straight through, and a later ``min(hi, NaN)`` yields ``hi``.
    Callers must reject non-finite values *before* clamping, not rely on the
    clamp to bound them.
    """
    return 0.0 if x < 0.0 else (1.0 if x > 1.0 else x)


class LiteGrip:
    """`litegrip.LiteGrip` 的 1.x 外观包装（只补入口，不改行为）。

    其余属性与方法（`config` / `connect` / `enable` / `get_state` /
    `load_calibration` / `open` / `close` / `disconnect` …）全部原样转发给底层
    SDK 实例，所以两代 SDK 都能用同一份 `gripper_server.py`。

    Args:
        channel: CAN 通道（`can0` / `can1`）。
        can_id: 夹爪电机 CAN ID。
        mst_id: 主机 ID；`None` = 用 SDK 自己的默认值（新 SDK 不接受 `None`，
            所以这里不传这个关键字）。
        **kwargs: 原样传给 SDK（`mount=` / `disable_on_disconnect=` …）。
    """

    def __init__(self, channel: str = "can0", can_id: int = 0x08,
                 mst_id=None, **kwargs) -> None:
        sdk_kwargs = dict(kwargs)
        sdk_kwargs["channel"] = channel
        sdk_kwargs["can_id"] = can_id
        if mst_id is not None:
            sdk_kwargs["mst_id"] = mst_id
        object.__setattr__(self, "_sdk", _sdk.LiteGrip(**sdk_kwargs))

    # ---- 1.x 入口 ----
    def send_mit_frame(self, q: float, kp: float, kd: float,
                       dq: float = 0.0, tau: float = 0.0) -> bool:
        """Send a single MIT control frame (1.x signature).

        Returns:
            True if the frame was sent; a ``False`` leaves the reason in
            :attr:`last_send_error` (forwarded from the SDK).
        """
        send = getattr(self._sdk, "_send_mit_frame", None)
        if send is None:
            send = getattr(self._sdk, "send_mit_frame", None)
        if send is None:  # pragma: no cover - 两代 SDK 都有入口，替身才可能缺
            raise LiteGripError("当前 litegrip SDK 没有发送 MIT 帧的入口")
        return bool(send(q, kp, kd, dq, tau))

    def poll(self, timeout_s: float = 0.0) -> bool:
        """Poll for one CAN frame and update cached motor state (1.x API).

        Returns:
            True if a status frame for this gripper was received.
        """
        poll = getattr(self._sdk, "poll", None)
        if callable(poll):
            return bool(poll(timeout_s=timeout_s))
        can = getattr(self._sdk, "_can", None)
        if can is None:
            return False
        # 新版 SDK 把 poll 移到了 CAN 层，但它自己读写帧都要拿 `_io_lock`。
        # `ping` 在 TCP 线程里也会读状态，不拿锁就可能和环里的发帧撞在一起
        # —— 老 SDK 的 `LiteGrip.poll` 原本也持这把锁。
        lock = getattr(self._sdk, "_io_lock", None)
        if lock is None:
            return bool(can.poll(timeout_s=timeout_s))
        with lock:
            return bool(can.poll(timeout_s=timeout_s))

    # ---- 透明转发 ----
    def __getattr__(self, name):
        # 只有本类没定义的属性才走到这里：把 config / connect / enable / …
        # 全部交给底层 SDK，控制环因此不必知道 SDK 是哪一代。
        return getattr(self._sdk, name)

    def __setattr__(self, name, value):
        if name == "_sdk":
            object.__setattr__(self, name, value)
        else:
            setattr(self._sdk, name, value)

    def __enter__(self):
        self._sdk.__enter__()
        return self

    def __exit__(self, *exc_info):
        return self._sdk.__exit__(*exc_info)
