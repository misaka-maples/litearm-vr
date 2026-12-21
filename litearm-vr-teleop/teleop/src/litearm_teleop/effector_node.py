"""Independent, pluggable end-effector control node and TCP-offset resolver.

Pure Python standard library at import time (zenoh / websockets are imported lazily
inside the runner) so launch scripts, Bridge tooling, and unit tests can import
`resolve_effector_selection`, `EffectorController`, and driver helpers without
pybullet, numpy, or pinocchio.
"""
from __future__ import annotations

import argparse
import asyncio
from dataclasses import dataclass
import importlib
import importlib.util
import inspect
import json
import math
import os
import shlex
import signal
import socket
import subprocess
import sys
import threading
import time
from typing import Any, Callable, Mapping

from litearm_teleop.config import DEFAULT_PATH, get, load
from litearm_teleop.vr_source import (
    DEFAULT_ARM_ID,
    DEFAULT_SOURCE,
    DEFAULT_ZENOH_CONNECT,
    DEFAULT_ZENOH_LISTEN,
    DEFAULT_ZENOH_MODE,
    ZenohFrameSource,
    frame_topic,
)

HAND_TO_SIDE = {"leftController": "left", "rightController": "right"}

DEFAULT_GRIPPER_REMOTE = "127.0.0.1:9003"
DEFAULT_HAND_REMOTE = "127.0.0.1:9004"

TRIGGER_THRESHOLD = 0.5
DEBOUNCE_S = 0.05
MIN_CLOSE_S = 0.5
RECV_TIMEOUT_S = 0.5


class EffectorConfigError(ValueError):
    """Invalid or mutually exclusive effector / TCP-offset configuration."""


@dataclass(frozen=True)
class EffectorSelection:
    """Resolved startup effector choice and calibrated flange-frame TCP offset."""

    kind: str  # "none" | "gripper" | "hand" | custom profile/name
    driver: str | None
    remote: str | None
    tcp_offset: tuple[float, float, float]
    offset_source: str
    fallback_warning: str | None = None


def _parse_addr(value: str | tuple[str, int]) -> tuple[str, int]:
    if isinstance(value, tuple) and len(value) == 2:
        return (str(value[0]), int(value[1]))
    raw = str(value).strip()
    if raw.startswith("["):
        host, sep, rest = raw[1:].partition("]")
        if not sep or not rest.startswith(":"):
            raise ValueError(f"无效 TCP 地址: {value!r}")
        return (host, int(rest[1:]))
    host, sep, port_s = raw.rpartition(":")
    if not sep or not host or not port_s:
        raise ValueError(f"无效 TCP 地址（期望 host:port）: {value!r}")
    return (host, int(port_s))


def _validate_tcp_offset(value: Any, label: str) -> tuple[float, float, float]:
    if not isinstance(value, (list, tuple)) or len(value) != 3:
        raise EffectorConfigError(f"{label} 须为 3 个数值 [x, y, z]（米），实际: {value!r}")
    out = []
    for item in value:
        if isinstance(item, bool):
            raise EffectorConfigError(f"{label} 含非数值项: {value!r}")
        try:
            num = float(item)
        except (TypeError, ValueError) as exc:
            raise EffectorConfigError(f"{label} 含非数值项: {value!r}") from exc
        if not math.isfinite(num):
            raise EffectorConfigError(f"{label} 含非有限数值: {value!r}")
        out.append(num)
    return (out[0], out[1], out[2])


def _clean_opt_str(value: Any) -> str | None:
    if value is None:
        return None
    text = str(value).strip()
    return text if text else None


def resolve_effector_selection(
    cfg: Mapping[str, Any] | None,
    *,
    cli_effector: str | None = None,
    cli_gripper: bool | None = None,
    cli_hand: bool | None = None,
    cli_driver: str | None = None,
    cli_remote: str | None = None,
    cli_gripper_remote: str | None = None,
    cli_hand_remote: str | None = None,
    cli_tcp_offset: list[float] | tuple[float, ...] | None = None,
    default_tcp_offset: tuple[float, float, float] = (0.0, 0.0, 0.0),
) -> EffectorSelection:
    """Resolve mutually exclusive effector selection and startup `tcp_offset`.

    Precedence for effector kind:
      1. Explicit CLI flag (`--gripper`, `--hand`, `--effector <kind>|none`, `--no-effector`).
      2. Config (`effector.kind`, or legacy `effector.gripper` / `effector.hand` minus
         any explicit `--no-gripper` / `--no-hand`).

    Precedence for `tcp_offset` (resolved once at startup):
      1. Explicit `--tcp-offset X Y Z` (including `0 0 0`).
      2. Active effector calibrated offset (`effector.gripper_tcp_offset`,
         `effector.hand_tcp_offset`, `effector.profiles.<kind>.tcp_offset`, or
         `effector.tcp_offset`).
      3. Fallback `tuning.tcp_offset` (or `default_tcp_offset`), emitting
         `fallback_warning` when an effector is active without calibration.
    """
    data = dict(cfg or {})
    eff_cfg = data.get("effector")
    eff_cfg = eff_cfg if isinstance(eff_cfg, dict) else {}

    norm_cli_eff = _clean_opt_str(cli_effector)
    if norm_cli_eff is not None and norm_cli_eff.lower() == "none":
        norm_cli_eff = "none"

    positives: list[str] = []
    if cli_gripper is True:
        positives.append("gripper")
    if cli_hand is True:
        positives.append("hand")
    if norm_cli_eff is not None and norm_cli_eff != "none":
        positives.append(norm_cli_eff)

    if len(set(positives)) > 1:
        raise EffectorConfigError(
            "末端执行器参数冲突：同时指定了 " + "、".join(sorted(set(positives)))
            + "（一次只能启用一种末端执行器）"
        )

    if norm_cli_eff == "none" and positives:
        raise EffectorConfigError(
            "末端执行器参数冲突：--no-effector/--effector none 不能与 "
            + "、".join(sorted(set(positives)))
            + " 同时使用"
        )
    if norm_cli_eff == "gripper" and cli_gripper is False:
        raise EffectorConfigError("末端执行器参数冲突：--effector gripper 与 --no-gripper 不能同时使用")
    if norm_cli_eff == "hand" and cli_hand is False:
        raise EffectorConfigError("末端执行器参数冲突：--effector hand 与 --no-hand 不能同时使用")

    if positives:
        kind = positives[0]
    elif norm_cli_eff == "none":
        kind = "none"
    else:
        cfg_kind_raw = _clean_opt_str(eff_cfg.get("kind"))
        if cfg_kind_raw is not None and cfg_kind_raw.lower() == "none":
            cfg_kind_raw = None
        cfg_gripper = bool(eff_cfg.get("gripper", False))
        cfg_hand = bool(eff_cfg.get("hand", False))

        if cli_gripper is False:
            cfg_gripper = False
            if cfg_kind_raw == "gripper":
                cfg_kind_raw = None
        if cli_hand is False:
            cfg_hand = False
            if cfg_kind_raw == "hand":
                cfg_kind_raw = None

        cfg_active: list[str] = []
        if cfg_kind_raw:
            cfg_active.append(cfg_kind_raw)
        if cfg_gripper:
            cfg_active.append("gripper")
        if cfg_hand:
            cfg_active.append("hand")

        unique_cfg = sorted(set(cfg_active))
        if len(unique_cfg) > 1:
            raise EffectorConfigError(
                "配置文件 effector 段冲突：同时启用了 " + "、".join(unique_cfg)
                + "（一次只能启用一种末端执行器）"
            )
        kind = unique_cfg[0] if unique_cfg else "none"

    profiles = eff_cfg.get("profiles")
    profile = profiles.get(kind) if (isinstance(profiles, dict) and isinstance(profiles.get(kind), dict)) else {}

    cfg_driver = _clean_opt_str(eff_cfg.get("driver"))
    cfg_remote = _clean_opt_str(eff_cfg.get("remote"))
    prof_driver = _clean_opt_str(profile.get("driver"))
    prof_remote = _clean_opt_str(profile.get("remote"))

    driver: str | None = None
    remote: str | None = None
    if kind == "gripper":
        driver = _clean_opt_str(cli_driver) or prof_driver or cfg_driver or "gripper"
        remote = (
            _clean_opt_str(cli_remote)
            or _clean_opt_str(cli_gripper_remote)
            or prof_remote
            or cfg_remote
            or _clean_opt_str(eff_cfg.get("gripper_remote"))
        )
        if driver == "gripper" and not remote:
            raise EffectorConfigError(
                "启用夹爪（--gripper / effector.gripper）需要 --gripper-remote host:port "
                "或配置 effector.gripper_remote"
            )
    elif kind == "hand":
        driver = _clean_opt_str(cli_driver) or prof_driver or cfg_driver or "hand"
        remote = (
            _clean_opt_str(cli_remote)
            or _clean_opt_str(cli_hand_remote)
            or prof_remote
            or cfg_remote
            or _clean_opt_str(eff_cfg.get("hand_remote"))
        )
        if driver == "hand" and not remote:
            raise EffectorConfigError(
                "启用灵巧手（--hand / effector.hand）需要 --hand-remote host:port "
                "或配置 effector.hand_remote"
            )
    elif kind != "none":
        driver = _clean_opt_str(cli_driver) or prof_driver or cfg_driver or (kind if ":" in kind else None)
        remote = _clean_opt_str(cli_remote) or prof_remote or cfg_remote
        if not driver:
            raise EffectorConfigError(
                f"自定义末端执行器 {kind!r} 缺少驱动定义：请指定 --effector-driver "
                f"（gripper|hand|command|module_or_path.py:ClassName）或在 effector.profiles.{kind}.driver 中配置"
            )
        if driver in ("gripper", "hand", "command") and not remote:
            raise EffectorConfigError(
                f"末端执行器 {kind!r} 使用驱动 {driver!r} 时需要 --effector-remote 或 effector.profiles.{kind}.remote"
            )

    # Resolve startup tcp_offset (never mutated at runtime).
    fallback_warning: str | None = None
    if cli_tcp_offset is not None:
        tcp_offset = _validate_tcp_offset(cli_tcp_offset, "--tcp-offset")
        offset_source = "cli:--tcp-offset"
    else:
        raw_base = get(data, "tuning.tcp_offset", None)
        base_offset = (
            _validate_tcp_offset(raw_base, "tuning.tcp_offset")
            if raw_base is not None
            else _validate_tcp_offset(default_tcp_offset, "default_tcp_offset")
        )
        if kind == "none":
            tcp_offset = base_offset
            offset_source = "tuning.tcp_offset"
        else:
            preset_key = None
            raw_preset = None
            if kind == "gripper":
                preset_key = "effector.gripper_tcp_offset"
                raw_preset = eff_cfg.get("gripper_tcp_offset")
                if raw_preset is None and "tcp_offset" in profile:
                    preset_key = "effector.profiles.gripper.tcp_offset"
                    raw_preset = profile.get("tcp_offset")
            elif kind == "hand":
                preset_key = "effector.hand_tcp_offset"
                raw_preset = eff_cfg.get("hand_tcp_offset")
                if raw_preset is None and "tcp_offset" in profile:
                    preset_key = "effector.profiles.hand.tcp_offset"
                    raw_preset = profile.get("tcp_offset")
            else:
                if profile.get("tcp_offset") is not None:
                    preset_key = f"effector.profiles.{kind}.tcp_offset"
                    raw_preset = profile.get("tcp_offset")
                elif eff_cfg.get("tcp_offset") is not None:
                    preset_key = "effector.tcp_offset"
                    raw_preset = eff_cfg.get("tcp_offset")
            if raw_preset is not None:
                tcp_offset = _validate_tcp_offset(raw_preset, preset_key or f"effector:{kind}")
                offset_source = f"effector:{kind}"
            else:
                tcp_offset = base_offset
                offset_source = f"fallback:tuning.tcp_offset({kind}未标定)"
                fallback_warning = (
                    f"[警告] 末端设备 {kind} 未配置标定 tcp_offset，"
                    f"已回退到 tuning.tcp_offset={[round(v, 6) for v in base_offset]} m"
                )

    return EffectorSelection(
        kind=kind,
        driver=driver,
        remote=remote,
        tcp_offset=tcp_offset,
        offset_source=offset_source,
        fallback_warning=fallback_warning,
    )


class EffectorDriver:
    """Base interface for replaceable independent end-effector drivers."""

    def open(self, side: str) -> None:
        raise NotImplementedError

    def close(self, side: str) -> None:
        raise NotImplementedError

    def on_frame(self, side: str, controller: Mapping[str, Any], now: float) -> None:
        """Optional continuous hook called on every tracked controller frame."""

    def check_health(self) -> tuple[bool, str]:
        return (True, "ok")

    def shutdown(self) -> None:
        """Release driver resources on exit."""


class _JsonLineTcpDriver(EffectorDriver):
    """TCP JSON-line client driver with reconnect backoff."""

    _LOG_TAG = "[末端][远端]"

    def __init__(self, remote: str, *, connect_timeout: float = 1.0,
                 backoff_s: float = 2.0) -> None:
        self._remote = str(remote)
        self._addr = _parse_addr(remote)
        self._connect_timeout = float(connect_timeout)
        self._backoff_s = float(backoff_s)
        self._sock: socket.socket | None = None
        self._lock = threading.Lock()
        self._last_connect = 0.0

    def _connect(self, *, force: bool = False, timeout: float | None = None) -> socket.socket | None:
        with self._lock:
            existing = self._sock
        if existing is not None:
            return existing
        now = time.monotonic()
        if not force and (now - self._last_connect) < self._backoff_s:
            return None
        self._last_connect = now
        eff_timeout = self._connect_timeout if timeout is None else float(timeout)
        try:
            sock = socket.create_connection(self._addr, timeout=eff_timeout)
            sock.settimeout(self._connect_timeout)
        except OSError as exc:
            print(f"{self._LOG_TAG} 连接失败 {self._addr}: {exc}", flush=True)
            return None
        with self._lock:
            self._sock = sock
        print(f"{self._LOG_TAG} 已连接 {self._addr}", flush=True)
        return sock

    def check_health(self) -> tuple[bool, str]:
        with self._lock:
            if self._sock is not None:
                return (True, f"{self._addr[0]}:{self._addr[1]} 已连接")
        try:
            sock = socket.create_connection(self._addr, timeout=0.3)
            sock.settimeout(self._connect_timeout)
        except OSError as exc:
            return (False, f"{self._addr[0]}:{self._addr[1]} 暂不可达: {exc}")
        with self._lock:
            self._sock = sock
        return (True, f"{self._addr[0]}:{self._addr[1]} 已连接")

    def _drop(self, sock: socket.socket) -> None:
        with self._lock:
            if self._sock is sock:
                self._sock = None
        try:
            sock.close()
        except OSError:
            pass

    def _send_payload(self, payload: Mapping[str, Any]) -> bool:
        sock = self._connect()
        if sock is None:
            return False
        try:
            sock.sendall((json.dumps(payload) + "\n").encode("utf-8"))
            return True
        except OSError as exc:
            print(f"{self._LOG_TAG} 发送失败: {exc}", flush=True)
            self._drop(sock)
            return False

    def shutdown(self) -> None:
        with self._lock:
            sock = self._sock
            self._sock = None
        if sock is not None:
            try:
                sock.close()
            except OSError:
                pass


class GripperTcpDriver(_JsonLineTcpDriver):
    """Adapter for `litearm-vr-follow/gripper_server.py` TCP JSON-line server (:9003)."""

    _LOG_TAG = "[夹爪][末端节点]"

    def close(self, side: str) -> None:
        self._send_payload({"cmd": "close"})

    def open(self, side: str) -> None:
        self._send_payload({"cmd": "open"})


class HandTcpDriver(_JsonLineTcpDriver):
    """Adapter for `litearm-vr-follow/hand_server.py` TCP JSON-line server (:9004)."""

    _LOG_TAG = "[灵巧手][末端节点]"

    def close(self, side: str) -> None:
        self._send_payload({"cmd": "close", "side": side})

    def open(self, side: str) -> None:
        self._send_payload({"cmd": "open", "side": side})


class CommandEffectorDriver(EffectorDriver):
    """Adapter that invokes a command template substituting `{cmd}`/`{action}` and `{side}`."""

    def __init__(self, remote: str, *, timeout_s: float = 2.0) -> None:
        self._template = str(remote).strip()
        if not self._template:
            raise EffectorConfigError("command 驱动需要非空命令模板（如 'my-tool {cmd} {side}'）")
        self._tokens = shlex.split(self._template)
        if not self._tokens:
            raise EffectorConfigError("command 驱动命令模板解析为空")
        self._timeout_s = float(timeout_s)

    def _run(self, action: str, side: str) -> None:
        argv = [
            tok.format(cmd=action, action=action, side=side)
            for tok in self._tokens
        ]
        try:
            subprocess.run(argv, check=False, timeout=self._timeout_s)
        except (OSError, subprocess.SubprocessError) as exc:
            print(f"[末端][command] 执行失败 {argv}: {exc}", flush=True)

    def close(self, side: str) -> None:
        self._run("close", side)

    def open(self, side: str) -> None:
        self._run("open", side)


_DRIVER_REGISTRY: dict[str, Callable[..., EffectorDriver]] = {
    "gripper": GripperTcpDriver,
    "hand": HandTcpDriver,
    "command": CommandEffectorDriver,
}


def register_driver(name: str, factory: Callable[..., EffectorDriver]) -> None:
    """Register a named effector driver factory."""
    key = str(name).strip()
    if not key:
        raise ValueError("driver name must be non-empty")
    _DRIVER_REGISTRY[key] = factory


def _import_driver_class(spec: str) -> Callable[..., EffectorDriver]:
    target, sep, attr = spec.partition(":")
    if not sep or not target.strip() or not attr.strip():
        raise EffectorConfigError(
            f"未知末端驱动 {spec!r}（内置: {', '.join(sorted(_DRIVER_REGISTRY))}；"
            "自定义插件格式: module_or_path.py:ClassName）"
        )
    target = target.strip()
    attr = attr.strip()
    if target.endswith(".py") or os.sep in target:
        path = os.path.abspath(os.path.expanduser(target))
        if not os.path.isfile(path):
            raise EffectorConfigError(f"末端驱动插件文件不存在: {path}")
        mod_name = f"_litearm_effector_plugin_{abs(hash(path))}"
        mod_spec = importlib.util.spec_from_file_location(mod_name, path)
        if mod_spec is None or mod_spec.loader is None:
            raise EffectorConfigError(f"无法加载末端驱动插件: {path}")
        module = importlib.util.module_from_spec(mod_spec)
        mod_spec.loader.exec_module(module)
    else:
        module = importlib.import_module(target)
    cls = getattr(module, attr, None)
    if cls is None or not callable(cls):
        raise EffectorConfigError(f"插件 {target!r} 中找不到可调用对象 {attr!r}")
    return cls


def _instantiate_driver(
    factory: Callable[..., EffectorDriver],
    *,
    remote: str | None = None,
    config: Mapping[str, Any] | None = None,
    kind: str | None = None,
) -> EffectorDriver:
    candidates = {"remote": remote, "config": dict(config or {}), "kind": kind}
    try:
        sig = inspect.signature(factory)
    except (TypeError, ValueError):
        return factory(remote) if remote is not None else factory()
    accepts_var_kw = any(
        p.kind == inspect.Parameter.VAR_KEYWORD for p in sig.parameters.values()
    )
    if accepts_var_kw:
        return factory(**candidates)
    kwargs = {name: val for name, val in candidates.items() if name in sig.parameters}
    if kwargs:
        return factory(**kwargs)
    pos_params = [
        p for p in sig.parameters.values()
        if p.kind in (inspect.Parameter.POSITIONAL_ONLY, inspect.Parameter.POSITIONAL_OR_KEYWORD)
    ]
    if pos_params and remote is not None:
        return factory(remote)
    return factory()


def load_driver(
    driver_spec: str,
    *,
    remote: str | None = None,
    config: Mapping[str, Any] | None = None,
    kind: str | None = None,
) -> EffectorDriver:
    """Instantiate a built-in registered driver or dynamic `module_or_path:ClassName` plugin."""
    spec = str(driver_spec).strip()
    factory = _DRIVER_REGISTRY.get(spec)
    if factory is None:
        factory = _import_driver_class(spec)
    return _instantiate_driver(factory, remote=remote, config=config, kind=kind)


def active_sides_from_config(
    *,
    dual: bool = False,
    upright: bool = False,
    side: bool = True,
    sides_override: str | None = None,
) -> tuple[str, ...]:
    if sides_override:
        norm = sides_override.strip().lower()
        if norm == "left":
            return ("left",)
        if norm == "right":
            return ("right",)
        if norm == "both":
            return ("left", "right")
        raise EffectorConfigError(f"无效 --sides 取值 {sides_override!r}（可选 left|right|both）")
    if dual:
        return ("left", "right")
    if upright or not side:
        return ("right",)
    return ("left",)


class EffectorController:
    """Debounced trigger edge + minimum hold-close state machine decoupled from arm IK."""

    def __init__(
        self,
        driver: EffectorDriver,
        *,
        sides: tuple[str, ...] = ("left", "right"),
        trigger_threshold: float = TRIGGER_THRESHOLD,
        debounce_s: float = DEBOUNCE_S,
        min_close_s: float = MIN_CLOSE_S,
        label: str = "effector",
    ) -> None:
        self._driver = driver
        self._sides = tuple(sides)
        self._trigger_threshold = float(trigger_threshold)
        self._debounce_s = float(debounce_s)
        self._min_close_s = float(min_close_s)
        self._label = str(label)

        self._trigger_prev = {s: False for s in self._sides}
        self._trigger_raw = {s: False for s in self._sides}
        self._trigger_since = {s: 0.0 for s in self._sides}
        self._last_close = {s: -1e9 for s in self._sides}

    @property
    def sides(self) -> tuple[str, ...]:
        return self._sides

    def handle_frame(self, data: Any, now: float | None = None) -> None:
        if not isinstance(data, dict) or "teleopInputFault" in data:
            return
        ts = time.monotonic() if now is None else float(now)
        for hand_key, side in HAND_TO_SIDE.items():
            if side not in self._sides:
                continue
            ctrl = data.get(hand_key)
            if not isinstance(ctrl, dict) or not ctrl.get("tracked", True):
                continue
            try:
                trigger = float(ctrl.get("trigger", 0.0))
            except (TypeError, ValueError):
                continue
            if not math.isfinite(trigger):
                continue

            self._driver.on_frame(side, ctrl, ts)

            pressed = trigger > self._trigger_threshold
            if pressed != self._trigger_raw[side]:
                self._trigger_since[side] = ts
                self._trigger_raw[side] = pressed

            stable = self._trigger_prev[side]
            if pressed != stable and (ts - self._trigger_since[side]) >= self._debounce_s:
                if pressed:
                    self._trigger_prev[side] = True
                    self._last_close[side] = ts
                    print(
                        f"[末端节点][{self._label}][{side}] trigger {trigger:.3f} 上升沿 → close",
                        flush=True,
                    )
                    self._driver.close(side)
                elif (ts - self._last_close[side]) >= self._min_close_s:
                    held = ts - self._last_close[side]
                    self._trigger_prev[side] = False
                    print(
                        f"[末端节点][{self._label}][{side}] trigger {trigger:.3f} 下降沿 → open"
                        f"（闭合保持 {held:.2f}s）",
                        flush=True,
                    )
                    self._driver.open(side)

    def shutdown(self) -> None:
        self._driver.shutdown()


def _handle_raw(controller: EffectorController, raw: str) -> None:
    try:
        data = json.loads(raw)
    except (ValueError, TypeError):
        return
    controller.handle_frame(data)


async def _serve_zenoh(
    controller: EffectorController,
    arm_id: str,
    mode: str,
    connect: str | None,
    listen: str | None,
    stop_event: asyncio.Event,
) -> None:
    loop = asyncio.get_running_loop()
    ready = asyncio.Event()
    source = ZenohFrameSource(
        frame_topic(arm_id),
        mode=mode,
        connect=connect,
        listen=listen,
        on_frame=lambda: loop.call_soon_threadsafe(ready.set),
    )
    source.start()
    print(f"[末端节点] 数据源: 中间层 zenoh 订阅 {source.describe()}", flush=True)
    try:
        while not stop_event.is_set():
            ready.clear()
            for raw in source.drain():
                _handle_raw(controller, raw)
            try:
                await asyncio.wait_for(ready.wait(), timeout=RECV_TIMEOUT_S)
            except asyncio.TimeoutError:
                pass
    finally:
        source.stop()
        print(
            f"[末端节点] [zenoh] 收帧 {source.frames_received}，丢帧 {source.frames_dropped}"
            + ("" if source.last_error is None else f"，最近一次: {source.last_error}"),
            flush=True,
        )


async def _serve_ws(
    controller: EffectorController,
    host: str,
    port: int,
    stop_event: asyncio.Event,
) -> None:
    import websockets

    async def _handler(websocket: Any) -> None:
        try:
            async for message in websocket:
                _handle_raw(controller, message)
        except websockets.exceptions.ConnectionClosed:
            pass

    async with websockets.serve(_handler, host, port):
        print(f"[末端节点] 数据源: WS 监听 ws://{host}:{port}", flush=True)
        await stop_event.wait()


def build_arg_parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(
        description="LiteArm 独立可替换末端执行器控制节点（直接订阅 vr_frame）"
    )
    ap.add_argument("--config", default=None, metavar="PATH",
                    help="配置文件（默认 config/teleop.yaml）")
    ap.add_argument("--source", choices=["zenoh", "ws"], default=None)
    ap.add_argument("--arm-id", default=None, metavar="ARM")
    ap.add_argument("--zenoh-mode", choices=["client", "peer", "router"], default=None)
    ap.add_argument("--zenoh-connect", default=None, metavar="EP[,EP…]")
    ap.add_argument("--zenoh-listen", default=None, metavar="EP[,EP…]")
    ap.add_argument("--host", default=None)
    ap.add_argument("--port", type=int, default=None)
    ap.add_argument("--dual", action=argparse.BooleanOptionalAction, default=None)
    ap.add_argument("--upright", action=argparse.BooleanOptionalAction, default=None)
    ap.add_argument("--side", action=argparse.BooleanOptionalAction, default=None)
    ap.add_argument("--sides", choices=["left", "right", "both"], default=None,
                    help="覆盖监听的手柄侧（默认按 dual/upright/side 推导）")
    ap.add_argument("--effector", default=None, metavar="KIND",
                    help="末端设备预设：none | gripper | hand | 自定义 profile 名")
    ap.add_argument("--no-effector", dest="effector", action="store_const", const="none",
                    help="不启用末端执行器")
    ap.add_argument("--effector-driver", default=None, metavar="DRIVER",
                    help="驱动名或插件：gripper | hand | command | module_or_path.py:ClassName")
    ap.add_argument("--effector-remote", default=None, metavar="TARGET",
                    help="远端服务 host:port 或 command 模板")
    ap.add_argument("--gripper", action=argparse.BooleanOptionalAction, default=None)
    ap.add_argument("--gripper-remote", default=None, metavar="HOST:PORT")
    ap.add_argument("--hand", action=argparse.BooleanOptionalAction, default=None)
    ap.add_argument("--hand-remote", default=None, metavar="HOST:PORT")
    ap.add_argument("--trigger-threshold", type=float, default=None)
    ap.add_argument("--debounce-s", type=float, default=None)
    ap.add_argument("--min-close-s", type=float, default=None)
    return ap


def main(argv: list[str] | None = None) -> int:
    parser = build_arg_parser()
    args = parser.parse_args(argv)
    cfg_path = args.config or DEFAULT_PATH
    try:
        cfg = load(cfg_path) if os.path.isfile(cfg_path) else {}
    except ValueError as exc:
        print(f"[末端节点][错误] 配置文件解析失败: {cfg_path}: {exc}", flush=True)
        return 2

    try:
        selection = resolve_effector_selection(
            cfg,
            cli_effector=args.effector,
            cli_gripper=args.gripper,
            cli_hand=args.hand,
            cli_driver=args.effector_driver,
            cli_remote=args.effector_remote,
            cli_gripper_remote=args.gripper_remote,
            cli_hand_remote=args.hand_remote,
        )
        dual = bool(get(cfg, "robot.dual", False)) if args.dual is None else bool(args.dual)
        upright = bool(get(cfg, "robot.upright", False)) if args.upright is None else bool(args.upright)
        side = bool(get(cfg, "robot.side", True)) if args.side is None else bool(args.side)
        if not dual:
            if args.upright is True and args.side is None:
                side = False
            elif args.side is True and args.upright is None:
                upright = False
            elif upright and args.side is not True:
                side = False
        sides = active_sides_from_config(
            dual=dual, upright=upright, side=side, sides_override=args.sides
        )
    except EffectorConfigError as exc:
        print(f"[末端节点][错误] {exc}", flush=True)
        return 2

    if selection.kind == "none" or not selection.driver:
        print("[末端节点] 当前未启用任何末端执行器（kind=none），退出", flush=True)
        return 0

    try:
        driver = load_driver(
            selection.driver,
            remote=selection.remote,
            config=cfg.get("effector") if isinstance(cfg.get("effector"), dict) else {},
            kind=selection.kind,
        )
    except EffectorConfigError as exc:
        print(f"[末端节点][错误] {exc}", flush=True)
        return 2

    print(
        f"[末端节点] 启用设备={selection.kind} 驱动={selection.driver} "
        f"远端={selection.remote or '-'} 监听手侧={','.join(sides)}",
        flush=True,
    )
    ok, detail = driver.check_health()
    if ok:
        print(f"[末端节点] 末端服务检查就绪: {detail}", flush=True)
    else:
        print(f"[警告] 末端服务检查未就绪（后台重连）: {detail}", flush=True)

    controller = EffectorController(
        driver,
        sides=sides,
        trigger_threshold=(
            float(get(cfg, "controller.trigger_threshold", TRIGGER_THRESHOLD))
            if args.trigger_threshold is None else float(args.trigger_threshold)
        ),
        debounce_s=(
            float(get(cfg, "controller.debounce_s", DEBOUNCE_S))
            if args.debounce_s is None else float(args.debounce_s)
        ),
        min_close_s=(
            float(get(cfg, "controller.min_close_s", MIN_CLOSE_S))
            if args.min_close_s is None else float(args.min_close_s)
        ),
        label=selection.kind,
    )

    source = args.source or get(cfg, "vr.source", DEFAULT_SOURCE)
    arm_id = args.arm_id or get(cfg, "vr.arm_id", DEFAULT_ARM_ID)
    zenoh_mode = args.zenoh_mode or get(cfg, "vr.zenoh_mode", DEFAULT_ZENOH_MODE)
    zenoh_connect = args.zenoh_connect if args.zenoh_connect is not None else get(cfg, "vr.zenoh_connect", DEFAULT_ZENOH_CONNECT)
    zenoh_listen = args.zenoh_listen if args.zenoh_listen is not None else get(cfg, "vr.zenoh_listen", DEFAULT_ZENOH_LISTEN)
    host = args.host or get(cfg, "server.host", "0.0.0.0")
    port = int(args.port if args.port is not None else get(cfg, "server.port", 8765))

    async def _run() -> int:
        stop_event = asyncio.Event()
        loop = asyncio.get_running_loop()

        def _stop() -> None:
            stop_event.set()

        for sig in (signal.SIGINT, signal.SIGTERM):
            try:
                loop.add_signal_handler(sig, _stop)
            except NotImplementedError:
                pass
        try:
            if source == "zenoh":
                await _serve_zenoh(controller, arm_id, zenoh_mode, zenoh_connect, zenoh_listen, stop_event)
            else:
                await _serve_ws(controller, host, port, stop_event)
        finally:
            controller.shutdown()
            print("[末端节点] 已退出", flush=True)
        return 0

    try:
        return asyncio.run(_run())
    except KeyboardInterrupt:
        controller.shutdown()
        return 130


if __name__ == "__main__":
    sys.exit(main())
