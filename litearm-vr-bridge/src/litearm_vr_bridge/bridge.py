"""服务装配：把收帧、转发、状态、兜底、进程启停拼成一个进程。

数据流（DESIGN 2.1）：

    头显 --ws--> HeadsetServer --原样--> TeleopPublisher --zenoh--> teleop
                     │
                     └── 统计 + TeleopGovernor ──┬──> FollowClient (start/hold/latch/stop/ping)
                                                 └──> StatusHub --ws--> litearm-studio

转发路径上只做两件小事：解析出 timestamp / gripActive（统计与兜底判据），
然后把**原始字符串**发出去。日志、事件、进程状态都在旁路。
"""

from __future__ import annotations

import asyncio
from datetime import datetime
import json
import logging
import os
from pathlib import Path
import socket
import time
from dataclasses import replace
from typing import Any, Callable, Iterable

from . import __version__
from . import ports
from . import settings
from .config import (
    Config,
    DEFAULT_GRIPPER_PORT,
    GRIPPER_SERVER_PROCESS,
    KIND_CUSTOM,
    KIND_RECORDER,
    RECORDER_PROCESS,
    VIEWERS,
    build_recorder_spec,
    format_endpoint,
    home_key_for_mount,
    option_value,
    parse_endpoint,
    rebuild_teleop_spec,
    reconfigure_effector,
    replace_viewer,
    with_follow_telemetry,
    with_teleop_telemetry,
)
from .events import EventLog
from .follow import FollowClient
from .frames import parse_frame
from .governor import Command, TeleopGovernor
from .headset import HeadsetServer
from .manifest import Manifest, ManifestError
from .metrics import HeadsetMetrics, LatencyEstimator
from . import protocol
from .session import close_session, describe, open_session
from .studio import StudioLink
from .teleop import TeleopPublisher
from .supervisor import ProcessSupervisor

log = logging.getLogger("litearm_vr_bridge")

__all__ = ["Bridge"]

PROCESS_NAMES = ("teleop", "follow_server", "status_aggregator")
# "following" = SDK 版 ArmState；"MOVE_JS"/"MOVE_MIT"/"MIT_ALL" = stm32 版逐帧跟随的 mode_name
MANAGED_ARM_STATES = ("following", "MOVE_JS", "MOVE_MIT", "MIT_ALL")

#: 这些配置项的改动可以在运行中的桥里当场生效（其余都是 restart 档，见 settings）。
_LIVE_ATTRS = ("log_level", "teleop_q_home", "teleop_single_q_home", "gripper_tcp_offset")


class Bridge:
    def __init__(self, cfg: Config, manifest: Manifest | None = None) -> None:
        self.cfg = cfg
        self.started_mono = time.monotonic()

        # 臂映射记录（哪条串口接在哪条臂）：启动时套进受管进程的命令行，
        # `arms.set` 之后重建。没有记录文件时是内存里的 config 默认值。
        self.manifest = manifest if manifest is not None else Manifest.load(cfg)
        spec_overrides = self.manifest.apply_to_processes(cfg)
        if spec_overrides != cfg.processes:
            self.cfg = replace(cfg, processes=spec_overrides)
        # 下面装配的组件都以"套过臂映射"的那份为准
        cfg = self.cfg

        # 配置覆盖层：`_file_overrides` 是落盘的那一份，`_effective_overrides` 是
        # **已经套进运行中 cfg** 的那一份。两者在 restart 档改动后会分叉 ——
        # 差值就是 `pending_restart`（存了但还没生效），不是"已经生效"。
        self._file_overrides: dict[str, Any] = dict(cfg.overrides)
        self._effective_overrides: dict[str, Any] = dict(cfg.overrides)
        self._base_env: dict[str, str] = dict(cfg.base_env or {})

        self.events = EventLog(ttl_ms=cfg.event_ttl_ms)
        self.metrics = HeadsetMetrics(latency=LatencyEstimator())
        self.governor = TeleopGovernor(
            warn_ms=cfg.frame_warn_ms,
            fallback_ms=cfg.frame_fallback_ms,
            fallback_enabled=cfg.fallback_enabled,
        )
        # zenoh 会话在 start() 里开（`--doctor` 和构造 Config 都不该碰网络）；
        # 帧发布器与状态口共用这一条会话。
        self.session: Any = None
        self.zenoh_error: str | None = None
        self.forwarder = TeleopPublisher(protocol.frame_topic(cfg.zenoh_arm_id))
        self.follow = FollowClient(cfg.follow_host, cfg.follow_port)
        self.supervisor = ProcessSupervisor(
            cfg.processes,
            log_dir=cfg.process_log_dir,
            on_exit=self._on_process_exit,
        )
        self.hub = StudioLink(
            self.snapshot,
            self.handle_action,
            status_topic=protocol.status_topic(cfg.zenoh_arm_id),
            rpc_topic=protocol.rpc_topic(cfg.zenoh_arm_id),
            status_hz=cfg.status_hz,
        )
        # 8765 从今只服务头显；上位机走 zenoh。`/healthz` 留在同一个口上 ——
        # zenoh 挂了的时候它是唯一的带外通道。
        self.headset = HeadsetServer(
            cfg.bridge_host,
            cfg.bridge_port,
            on_frame=self._on_headset_frame,
            health_provider=self.health,
        )

        # 默认透传：桥存在的意义是垫片，不改变原有链路行为；
        # teleop.stop / estop 会关上它（并 latch）。
        self._forward_enabled = True
        self._pump_event = asyncio.Event()
        self._watchdog_s = 0.05
        self._closing = False
        self._tasks: list[asyncio.Task[None]] = []
        self._fallback_hold_ok = False
        self._last_hold_try_mono = 0.0

        # 会话关节遥测自动录制状态（up.sh --record / teleop.start record=true）
        self._active_telemetry_endpoints: dict[str, str] = {}
        self._recording_enabled: bool = bool(cfg.record_telemetry)
        self._recording_path: Path | None = None
        self._recording_endpoints: tuple[str, ...] = ()
        self._recording_error: str | None = None
        self._recording_upstreams: set[str] = set()

        # 夹爪服务启动校验与使能超时（测试里可覆写）
        self._gripper_ready_timeout_s = 5.0
        self._gripper_settle_s = 0.4
        self._gripper_enable_timeout_s = 3.0
        self._teleop_rpc_timeout_s = 2.5

    # ── 生命周期 ────────────────────────────────────────────────────────────
    async def start(self) -> None:
        self._log_startup()
        # 头显口与看门狗**先**起来，zenoh 放后面：会话开不起来（zenoh 没装、端口被占）
        # 也不能推迟收帧和掉线兜底这两条安全路径。
        await self.headset.start()
        self._tasks = [
            asyncio.create_task(self._watchdog_loop(), name="watchdog"),
            asyncio.create_task(self._ping_loop(), name="ping"),
        ]
        await self._start_zenoh()
        if not self.cfg.fallback_enabled:
            log.warning("兜底已关闭（FALLBACK_ENABLED=0）：无帧只会告警，不会自动 hold")
        if not self.cfg.processes:
            log.warning("没有受管进程：要么没 init submodule（git submodule update --init）、"
                        "要么 *_CMD 被显式留空 —— process.* 动作将返回失败")
        if self.cfg.legacy_env:
            # 认是认了（见 config.LEGACY_ENV_PREFIX），但得让人知道该改
            log.warning(
                "配置里还在用旧变量名 %s：本次已按兼容处理，请改成 TELEOP_* "
                "（`--doctor` 也会提示；旧名字将来会删）",
                "、".join(self.cfg.legacy_env),
            )

    async def _start_zenoh(self) -> None:
        """开会话、起帧发布器。

        **失败不抛。** zenoh 起不来（没装、端口被占、router 连不上）时，桥仍要收帧、
        要看门狗、要掉线兜底 —— 那三条是安全路径，不能因为"上位机看不到"就一起停。
        这时 `snapshot()["zenoh"]["ready"]` 是 false，`/healthz` 也照实报。
        """
        loop = asyncio.get_running_loop()
        try:
            self.session = await asyncio.to_thread(open_session, self.cfg)
        except Exception as exc:  # noqa: BLE001
            self.zenoh_error = f"{type(exc).__name__}: {exc}"
            log.error("zenoh 会话开不起来：%s —— 帧不会发给 teleop，"
                      "上位机也看不到状态（其余功能不受影响）", self.zenoh_error)
            return
        self.forwarder.start(
            self.session,
            # 回调来自发布线程，切回事件循环 —— 计数器归 HeadsetMetrics 一个主人
            on_sent=lambda cost: loop.call_soon_threadsafe(self.metrics.on_forwarded, cost),
            on_dropped=lambda: loop.call_soon_threadsafe(self.metrics.on_dropped),
        )
        log.info("帧发布：%s（等 teleop 订阅）",
                 protocol.frame_topic(self.cfg.zenoh_arm_id))
        self.hub.start(self.session, loop)

    async def close(self) -> None:
        if self._closing:
            return
        self._closing = True
        log.info("正在关闭 ...")

        # 关之前先把机械臂按住：正在跟随时发一次 latch（尽力而为，别拖太久）
        if self.governor.following:
            try:
                await asyncio.wait_for(self.follow.latch(), timeout=1.5)
                self._add_event("warn", "shutdown_latch",
                                "桥退出前下发 latch：机械臂就地持位")
            except Exception as exc:  # noqa: BLE001
                log.warning("退出前 latch 失败：%s", exc)

        for task in self._tasks:
            task.cancel()
        for task in self._tasks:
            try:
                await task
            except (asyncio.CancelledError, Exception):  # noqa: BLE001
                pass
        self._tasks = []

        await self.headset.close()
        await asyncio.to_thread(self.hub.stop)
        # 停线程 / 关会话都是同步阻塞的，扔到线程里做，别卡住事件循环的收尾
        await asyncio.to_thread(self.forwarder.stop)
        await asyncio.to_thread(close_session, self.session)
        self.session = None
        await self.follow.close()

        if self.cfg.stop_processes_on_exit:
            for name in ("effector", "teleop", GRIPPER_SERVER_PROCESS, "follow_server", "status_aggregator"):
                if self.supervisor.running(name):
                    try:
                        await self.supervisor.stop(name)
                    except Exception as exc:  # noqa: BLE001
                        log.warning("停止 %s 失败：%s", name, exc)
                    finally:
                        self._active_telemetry_endpoints.pop(name, None)
            if self.supervisor.running(RECORDER_PROCESS):
                await asyncio.sleep(0.05)
                await self._stop_recording(reason="bridge_close")
            await self.supervisor.stop_all()
        elif self.supervisor.running(RECORDER_PROCESS):
            await self._stop_recording(reason="bridge_close")
        log.info("已关闭")

    # ── 收帧路径 ────────────────────────────────────────────────────────────
    async def _on_headset_frame(self, raw: str, now_mono: float, now_wall_ms: float) -> None:
        info = parse_frame(raw)
        self.metrics.on_frame(now_mono, now_wall_ms, info)
        self.governor.on_frame(now_mono, info)

        if self._forward_enabled:
            # 只入队，不等网络（网络在 zenoh-pub 线程上）。成败由回调记账，
            # 见 `_on_frame_sent` / `_on_frame_dropped`。
            self.forwarder.offer(raw)
        else:
            self.metrics.on_blocked()

        # 命令下发走旁路任务，不占转发路径
        self._pump_event.set()

    # ── 旁路任务 ────────────────────────────────────────────────────────────
    async def _watchdog_loop(self) -> None:
        while not self._closing:
            try:
                await asyncio.wait_for(self._pump_event.wait(), timeout=self._watchdog_s)
            except asyncio.TimeoutError:
                pass
            self._pump_event.clear()
            now_mono = time.monotonic()
            try:
                self.governor.tick(now_mono)
                await self._pump_governor(now_mono)
                await self._ensure_fallback_hold(now_mono)
            except Exception as exc:  # noqa: BLE001
                log.error("看门狗循环异常：%s", exc)
            self.supervisor.refresh()
            if (
                self.supervisor.running(RECORDER_PROCESS)
                and self._recording_upstreams
                and not any(
                    self.supervisor.running(name) for name in self._recording_upstreams
                )
            ):
                try:
                    await self._stop_recording(reason="upstream_exited")
                except Exception as exc:  # noqa: BLE001
                    log.warning("上游退出后收尾录制失败：%s", exc)

    async def _ping_loop(self) -> None:
        while not self._closing:
            started = time.monotonic()
            try:
                await self.follow.ping()
            except Exception as exc:  # noqa: BLE001
                log.debug("ping 异常：%s", exc)
            elapsed = time.monotonic() - started
            await asyncio.sleep(max(self.cfg.ping_interval_s - elapsed, 0.05))

    async def _pump_governor(self, now_mono: float) -> None:
        self._flush_alarms()
        await self._flush_commands(now_mono)

    def _flush_alarms(self) -> None:
        """把状态机的告警落成事件：同步、无 await，保证与状态翻转同时生效。"""
        for alarm in self.governor.drain_alarms():
            self._add_event(alarm.level, alarm.code, alarm.message, alarm.data)

    async def _flush_commands(self, now_mono: float) -> list[dict[str, Any]]:
        """把排队的命令发出去，返回每一条的结果（动作回执要用）。"""
        results: list[dict[str, Any]] = []
        for command in self.governor.drain_commands():
            results.append(await self._run_command(command, now_mono))
        return results

    async def _run_command(self, command: Command, now_mono: float) -> dict[str, Any]:
        action = command.action
        if action == "hold":
            self._last_hold_try_mono = now_mono
        # 安全路径（掉线兜底）用更短的超时：跟随服务不通时也不能把看门狗按在地上，
        # 否则 tick / 命令泵会被一个 3s 的请求超时堵住。
        timeout_s = 1.0 if command.reason.startswith("no_frame") else None
        try:
            reply = await self._send_follow(action, timeout_s=timeout_s)
        except Exception as exc:  # noqa: BLE001
            reply = None
            log.warning("下发 %s 异常：%s", action, exc)

        ok = isinstance(reply, dict) and bool(reply.get("ok"))
        if action == "hold" and self.governor.fallback_active:
            self._fallback_hold_ok = ok
        data = {"action": action, "reason": command.reason, "ok": ok}
        if isinstance(reply, dict):
            data["reply"] = reply
        level = "info" if ok else "danger"
        code = f"{action}_done" if ok else f"{action}_failed"
        verb = {"hold": "就地保持（不 movej）", "latch": "就地持位",
                "stop": "急停", "start": "开始跟随"}.get(action, action)
        message = (
            f"{verb}指令已下发（{command.reason}）"
            if ok
            else f"{verb}指令下发失败（{command.reason}）：跟随服务 {self.cfg.follow_endpoint} 不可达或拒绝"
        )
        self._add_event(level, code, message, data)
        return data

    async def _ensure_fallback_hold(self, now_mono: float) -> None:
        """兜底 hold 没成功就重试（安全动作，直到跟随服务确认）。"""
        if not self.governor.fallback_active:
            self._fallback_hold_ok = False
            return
        if self._fallback_hold_ok:
            return
        if now_mono - self._last_hold_try_mono < 1.0:
            return
        self._last_hold_try_mono = now_mono
        reply = await self._send_follow("hold", timeout_s=1.0)
        self._fallback_hold_ok = isinstance(reply, dict) and bool(reply.get("ok"))
        if self._fallback_hold_ok:
            self._add_event("warn", "fallback_hold_retry",
                            "兜底 hold 重试成功：机械臂已就地保持", {"reply": reply})
        else:
            log.error("兜底 hold 重试失败：跟随服务 %s 无响应", self.cfg.follow_endpoint)

    async def _send_follow(
        self, action: str, *, timeout_s: float | None = None
    ) -> dict[str, Any] | None:
        if action == "hold":
            return await self.follow.hold(timeout_s=timeout_s or 3.0)
        if action == "latch":
            return await self.follow.latch(timeout_s=timeout_s or 3.0)
        if action == "stop":
            return await self.follow.stop(timeout_s=timeout_s or 2.0)
        if action == "start":
            return await self.follow.start(timeout_s=timeout_s or 3.0)
        raise ValueError(f"不支持的跟随指令 {action!r}")

    # ── 动作接口（DESIGN 4.2） ──────────────────────────────────────────────
    async def handle_action(self, message: dict[str, Any]) -> dict[str, Any]:
        """处理一条动作，返回回执。

        回执**同时**照旧写进快照的 `events` —— 上位机界面读的是那边，`ctl` 的码表也读
        那边；query 的回执只是让"这条命令到底送到没有、下游接没接"当场就有答案。
        两条都不能少：events 是持久的、谁都能看见的，回执是即时的、只给发起方。
        """
        action = str(message.get("action") or "")
        now_mono = time.monotonic()
        log.info("收到动作：%s %s", action, {k: v for k, v in message.items() if k != "action"})

        if self._closing:
            # 退出途中收到新动作：如实回绝，别让它排进队列里没人管
            return _receipt_error("ShuttingDown", "桥正在退出，不接受新动作")

        if action == "teleop.start":
            # 按次的显示选择：Studio 自己有 3D 预览，开始遥操时传 `viewer=none`，
            # 只为**本次拉起**的 teleop 换掉 `--viewer` —— 不改配置、不影响别的调用方。
            # 老版本上位机不传这个参数，行为与以前完全一样。
            viewer = message.get("viewer")
            if viewer is not None:
                viewer = str(viewer)
                if viewer not in VIEWERS:
                    return _receipt_error(
                        "BadRequest",
                        f"viewer={viewer!r} 不认（只能是 {'/'.join(VIEWERS)}）",
                    )

            req_effector = message.get("effector")
            req_tcp_raw = message.get("tcp_offset")
            req_tcp: tuple[float, float, float] | None = None
            if req_tcp_raw is not None:
                if not isinstance(req_tcp_raw, (list, tuple)) or len(req_tcp_raw) != 3:
                    return _receipt_error("BadRequest", "tcp_offset 须为 3 个数值 [x, y, z]")
                try:
                    import math
                    vals = tuple(float(v) for v in req_tcp_raw)
                    if not all(math.isfinite(v) for v in vals):
                        raise ValueError("non-finite")
                    req_tcp = (vals[0], vals[1], vals[2])
                except (TypeError, ValueError):
                    return _receipt_error("BadRequest", "tcp_offset 须为 3 个有限数值 [x, y, z]")

            if req_effector is None and self.cfg.effector_conflict:
                return _receipt_error("BadRequest", self.cfg.effector_conflict)

            self.supervisor.refresh()
            if req_effector is not None or req_tcp is not None:
                next_kind = (
                    str(req_effector).strip() or "none"
                    if req_effector is not None else self.cfg.effector_kind
                )
                if next_kind.lower() == "none":
                    next_kind = "none"
                next_driver = (
                    str(message.get("effector_driver") or "").strip()
                    if "effector_driver" in message
                    else ("" if req_effector is not None else self.cfg.effector_driver)
                )
                next_remote = (
                    str(message.get("effector_remote") or "").strip()
                    if "effector_remote" in message
                    else ("" if req_effector is not None else self.cfg.effector_remote)
                )
                changed = (
                    next_kind != self.cfg.effector_kind
                    or next_driver != self.cfg.effector_driver
                    or (next_remote != "" and next_remote != self.cfg.effector_remote)
                    or (req_tcp is not None and req_tcp != self.cfg.teleop_tcp_offset)
                )
                if changed:
                    for pname in ("effector", GRIPPER_SERVER_PROCESS, "teleop"):
                        if self.supervisor.running(pname):
                            await self._stop_process(pname)
                    self.cfg = reconfigure_effector(
                        self.cfg,
                        kind=next_kind,
                        driver=next_driver,
                        remote=next_remote,
                        tcp_offset=req_tcp,
                    )
                    self.supervisor.respec(self.cfg.processes)
                    for pname in ("effector", GRIPPER_SERVER_PROCESS):
                        if pname not in self.cfg.processes:
                            self.supervisor.unconfigure(pname)
                    self._add_event(
                        "info", "effector_reconfigured",
                        f"已切换末端设备为 {self.cfg.effector_kind}",
                        {
                            "effector": self.cfg.effector_kind,
                            "remote": self.cfg.effector_remote or None,
                            "tcp_offset": (
                                list(self.cfg.teleop_tcp_offset)
                                if self.cfg.teleop_tcp_offset is not None else None
                            ),
                        },
                    )
            if "record" in message:
                record = bool(message.get("record"))
            else:
                record = bool(
                    self.cfg.record_telemetry
                    or self.supervisor.running(RECORDER_PROCESS)
                )
            raw_record_dir = message.get("record_dir")
            if isinstance(raw_record_dir, str) and raw_record_dir.strip():
                record_dir = Path(os.path.expanduser(raw_record_dir.strip()))
            else:
                record_dir = self.cfg.record_dir or self.cfg.process_log_dir

            resolved_record_dir: Path | None = None
            if record:
                precheck_err = self._precheck_recording_start(record_dir)
                if precheck_err is not None:
                    return precheck_err
                resolved_record_dir = record_dir.expanduser().resolve()

            self._forward_enabled = True
            started, failures = await self._ensure_processes(
                viewer=viewer, record=record
            )
            critical = [f for f in failures
                        if f["process"] in ("teleop", "follow_server")]
            if critical:
                self._forward_enabled = False
                for pname in reversed(started):
                    await self._stop_process(pname)
                err_text = "；".join(f"{f['process']}：{f['error']}" for f in critical)
                err_text = f"进程启动失败，遥操未开始 —— {err_text}"
                self._add_event("danger", "teleop_start_failed", err_text,
                                {"processes": critical})
                return _receipt_error("ProcessStartFailed", err_text,
                                      {"processes": critical})
            non_critical = [
                f for f in failures if f["process"] in ("effector", GRIPPER_SERVER_PROCESS)
            ]
            for item in non_critical:
                if item["process"] == GRIPPER_SERVER_PROCESS:
                    self._add_event(
                        "warn", "gripper_start_warning",
                        f"夹爪服务未就绪（七轴遥操继续运行）：{item['error']}",
                        {"processes": [item]},
                    )
                else:
                    self._add_event(
                        "warn", "effector_start_warning",
                        f"独立末端节点未启动（七轴遥操继续运行）：{item['error']}",
                        {"processes": [item]},
                    )

            if record and resolved_record_dir is not None:
                endpoints = self._collect_telemetry_endpoints()
                if (
                    self.supervisor.running(RECORDER_PROCESS)
                    and tuple(self._recording_endpoints) == endpoints
                    and self._recording_path is not None
                ):
                    self._recording_enabled = True
                    self._recording_error = None
                    self._add_event(
                        "info",
                        "recording_started",
                        f"关节遥测录制运行中：{self._recording_path}",
                        {
                            "path": str(self._recording_path),
                            "endpoints": list(endpoints),
                            "already_running": True,
                        },
                    )
                else:
                    if self.supervisor.running(RECORDER_PROCESS):
                        await self._stop_recording(reason="restart")
                    rec_ok, rec_err = await self._start_recording(
                        resolved_record_dir, endpoints
                    )
                    if not rec_ok:
                        self._forward_enabled = False
                        for pname in reversed(started):
                            await self._stop_process(pname)
                        err_text = f"关节遥测录制启动失败，遥操未开始 —— {rec_err}"
                        self._recording_enabled = True
                        self._recording_error = rec_err or "启动失败"
                        self._add_event(
                            "danger",
                            "recording_start_failed",
                            err_text,
                            {"error": self._recording_error},
                        )
                        return _receipt_error(
                            "RecordingStartFailed",
                            err_text,
                            {"error": self._recording_error},
                        )

            self.governor.on_teleop_start(now_mono)
            # 状态与事件先一起落地，别让中间的快照出现"已开始但没事件"
            self._flush_alarms()
            self._add_event(
                "info", "teleop_started",
                "已开始 VR 遥操：转发打开，等待头显 grip",
                {"forward_enabled": True},
            )
            if started:
                await self._wait_for_teleop(2.5)
            commands = await self._flush_commands(now_mono)
            if record:
                self.supervisor.refresh()
                if not self.supervisor.running(RECORDER_PROCESS):
                    self._forward_enabled = False
                    self.governor.on_teleop_stop(time.monotonic())
                    self._flush_alarms()
                    await self._flush_commands(time.monotonic())
                    for pname in reversed(started):
                        await self._stop_process(pname)
                    err_text = (
                        f"关节遥测录制进程意外退出，遥操已中止 —— "
                        f"{self._recording_error or '录制进程未保持运行'}"
                    )
                    self._add_event(
                        "danger",
                        "recording_start_failed",
                        err_text,
                        {"error": self._recording_error},
                    )
                    return _receipt_error(
                        "RecordingStartFailed",
                        err_text,
                        {"error": self._recording_error},
                    )
                return _receipt(
                    "teleop_started",
                    commands,
                    {"recording": self._recording_state()},
                )
            return _receipt("teleop_started", commands)

        if action == "teleop.stop":
            # 顺序要求（DESIGN 6.3）：先不发帧，再 latch，避免"先松手再持位"的空窗
            self._forward_enabled = False
            self.governor.on_teleop_stop(now_mono)
            self._flush_alarms()
            self._add_event(
                "info", "teleop_stopped",
                "已停止 VR 遥操：转发已关闭，并已请求就地持位",
            )
            commands = await self._flush_commands(now_mono)
            if self.supervisor.running(RECORDER_PROCESS):
                await asyncio.sleep(0.1)
                await self._stop_recording(reason="teleop.stop")
            return _receipt("teleop_stopped", commands)

        if action == "estop":
            self._forward_enabled = False
            self.governor.on_estop(now_mono)
            self._flush_alarms()
            # 急停的回执必须带上**跟随服务接没接受** —— 只说"桥听见了"没用，
            # 要停的是机械臂。这就是当初选 query 而不是 pub 的原因。
            commands = await self._flush_commands(now_mono)
            if self.supervisor.running(RECORDER_PROCESS):
                await asyncio.sleep(0.1)
                await self._stop_recording(reason="estop")
            return _receipt("estop_sent", commands)

        if action in ("process.start", "process.stop"):
            names = self._action_process_names(message)
            if not names:
                self._add_event("warn", "action_failed", "process.* 需要 name/processes 参数")
                return _receipt_error("BadRequest", "process.* 需要 name/processes 参数")
            results = []
            for name in names:
                if action == "process.start":
                    results.append(await self._start_process(name))
                elif name == RECORDER_PROCESS:
                    stop_reply = await self._stop_recording(reason="process.stop")
                    results.append(stop_reply or {"ok": True, "already_stopped": True})
                else:
                    results.append(await self._stop_process(name))
            if (
                action == "process.stop"
                and self.supervisor.running(RECORDER_PROCESS)
                and self._recording_upstreams
                and not any(
                    self.supervisor.running(u) for u in self._recording_upstreams
                )
            ):
                await asyncio.sleep(0.05)
                await self._stop_recording(reason="process.stop")
            ok = all(r.get("ok") for r in results)
            code = "process_started" if action == "process.start" else "process_stopped"
            if not ok:
                failed = [r for r in results if not r.get("ok")]
                detail_err = "；".join(
                    f"{r.get('name')}: {r.get('error') or '失败'}"
                    if r.get("name")
                    else str(r.get("error") or "失败")
                    for r in failed
                )
                verb = "启动" if action == "process.start" else "停止"
                msg = f"{verb}失败：{detail_err}" if detail_err else f"{verb}失败"
                return _receipt_error("ProcessFailed", msg, {"processes": results})
            return _receipt(code, [], {"processes": results})

        if action in ("event.ack", "event.clear"):
            event_id = message.get("id")
            removed = self.events.clear(
                int(event_id) if isinstance(event_id, (int, float, str)) and str(event_id).isdigit()
                else None
            )
            self._add_event("info", "events_cleared", f"已清空 {removed} 条事件")
            return _receipt("events_cleared", [], {"removed": removed})

        # ── 上位机 VR 页的硬件与配置面（桥的臂映射 / 配置面板） ──────────────
        if action == "ports.list":
            return self._action_ports_list()

        if action == "arms.set":
            return self._action_arms_set(message)

        if action == "config.schema":
            return self._action_config_schema()

        if action == "config.set":
            return await self._action_config_set(message)

        if action == "config.reset":
            return await self._action_config_reset(message)

        if action in ("teleop.set_home", "home.set"):
            return await self._action_teleop_set_home(message)

        if action in ("ping", "status", "snapshot"):
            self._add_event("info", "pong", "桥在线", {"bridge_version": __version__})
            # 顺手把当前快照回过去：动作通道通不通，不用等下一拍状态就能确认
            return _receipt("pong", [], {"bridge_version": __version__,
                                        "snapshot": self.snapshot()})

        self._add_event("warn", "unknown_action", f"未知动作：{action or '(空)'}")
        return _receipt_error("UnknownAction", f"未知动作：{action or '(空)'}")

    @staticmethod
    def _action_process_names(message: dict[str, Any]) -> list[str]:
        raw: list[Any] = []
        for key in ("name", "process", "processes"):
            value = message.get(key)
            if isinstance(value, str):
                raw.append(value)
            elif isinstance(value, (list, tuple)):
                raw.extend(value)
        names: list[str] = []
        for item in raw:
            if isinstance(item, str) and item and item not in names:
                names.append(item)
        return names

    # ── 硬件与配置面（上位机 VR 页的臂映射卡 / 配置弹窗） ────────────────────
    def _action_ports_list(self) -> dict[str, Any]:
        return _receipt("ports_listed", [], ports.describe(
            self.cfg, self.supervisor, self.manifest
        ))

    def _action_arms_set(self, message: dict[str, Any]) -> dict[str, Any]:
        devices = message.get("devices")
        grippers = message.get("grippers")
        effectors = message.get("effectors")
        devices = {} if devices is None else devices
        grippers = {} if grippers is None else grippers
        effectors = {} if effectors is None else effectors
        if not isinstance(devices, dict) or not isinstance(grippers, dict) or not isinstance(effectors, dict):
            return self._action_refused(
                "BadRequest",
                "arms.set 的参数是表：devices（{臂身份: 串口}）、"
                "effectors（{槽位: {kind, device, endpoint}}）或兼容参数 grippers（{臂身份: CAN 口}）",
            )
        if not devices and not grippers and not effectors:
            return self._action_refused(
                "BadRequest", "arms.set 需要 devices 或 effectors/grippers 参数"
            )

        follow = self.cfg.processes.get("follow_server")
        if follow is not None and follow.kind == KIND_CUSTOM:
            return self._action_refused(
                "Unsupported",
                "跟随服务的命令是自定义的（FOLLOW_SERVER_CMD）：桥改不了它的串口。"
                "请把口写进那条命令，或去掉 FOLLOW_SERVER_CMD 让桥托管",
            )
        aggregator = self.cfg.processes.get("status_aggregator")
        if aggregator is not None and aggregator.kind == KIND_CUSTOM:
            return self._action_refused(
                "Unsupported",
                "汇总服务的命令是自定义的（STATUS_AGGREGATOR_CMD）：桥改不了它的 "
                "--arm / --gripper。请把口写进那条命令，或去掉 STATUS_AGGREGATOR_CMD "
                "让桥托管",
            )

        busy = self._link_busy()
        if busy is not None:
            return self._action_refused(
                "Busy",
                f"{busy} 正在运行：命令行里的串口是**启动那一刻冻下来的**，"
                "现在改只会让界面和真机说的不一样。先停掉它们（process.stop 或 "
                "--ctl down）再改",
            )

        try:
            changed, records = self.manifest.prepare(devices, grippers, effectors=effectors)
        except ManifestError as exc:
            return self._action_refused("BadRequest", str(exc))

        if not changed:
            return _receipt(
                "arms_set", [],
                {
                    "arms": self.manifest.view(self.cfg),
                    "applied": [],
                    "note": "与当前一致，没有改动",
                },
            )
        if self.manifest.path is None:
            return self._action_refused(
                "ConfigUnavailable",
                "这台桥没有可写的臂映射记录文件（BRIDGE_MANIFEST_FILE 未设置）",
            )
        try:
            self.manifest.save(records)
        except OSError as exc:
            return self._action_refused(
                "ConfigWriteFailed",
                f"臂映射记录写不进去（{self.manifest.path}）：{exc}",
            )

        # 落盘成功才改内存 —— 写失败时界面与记录都不能动
        self.manifest.commit(records)
        view = self.manifest.view(self.cfg)
        specs = self.manifest.apply_to_processes(self.cfg)
        self.cfg = replace(self.cfg, processes=specs)
        self.supervisor.respec(specs)
        self._add_event(
            "info", "arms_set",
            f"臂映射已确认并写入 {self.manifest.path}：{'、'.join(changed)}",
            {"applied": changed, "arms": view},
        )
        return _receipt("arms_set", [], {"arms": view, "applied": changed})

    def _action_config_schema(self) -> dict[str, Any]:
        return _receipt(
            "config_schema", [],
            settings.schema(
                self.cfg,
                file_overrides=self._file_overrides,
                effective=self._effective_overrides,
                base_env=self._base_env,
                pending_restart=self._pending_restart(),
                overrides_path=self.cfg.overrides_path,
            ),
        )

    async def _action_config_set(self, message: dict[str, Any]) -> dict[str, Any]:
        patch = message.get("config")
        if not isinstance(patch, dict) or not patch:
            return self._action_refused(
                "BadRequest",
                'config.set 需要 config 参数：{段: {键: 值}}，'
                '如 {"machine": {"real": false}}',
            )
        coerced: dict[str, Any] = {}
        for section, table in patch.items():
            if not isinstance(table, dict):
                return self._action_refused(
                    "BadRequest", f"config.set 的 [{section}] 得是一张表（{{键: 值}}）"
                )
            for key, value in table.items():
                path = f"{section}.{key}"
                spec = settings.BY_PATH.get(path)
                if spec is None:
                    return self._action_refused(
                        "BadRequest", f"不认识的配置项 {path}（认得的见 config.schema）"
                    )
                if not spec.writable:
                    return self._action_refused(
                        "BadRequest", f"{path} 不从页面上改 —— {spec.locked_why}"
                    )
                try:
                    coerced[path] = settings.coerce(spec, value)
                except settings.SettingsError as exc:
                    return self._action_refused("BadRequest", str(exc))

        if not coerced:
            return self._action_refused("BadRequest", "config.set 没有给任何配置项")
        if self.cfg.overrides_path is None:
            return self._action_refused(
                "ConfigUnavailable",
                "这台桥没有可写的配置覆盖文件（不是从 EnvironmentFile 启动的？）",
            )

        # 覆盖层要写成什么样：值等于**运行中**的值 = 不该有覆盖（把旧覆盖撤掉，
        # 别让它在下一次重启时突然生效）；值不同才写进去。拿这份"目标覆盖层"
        # 与落盘那份比，才分得清"真的改了"和"与当前一致"。
        targets: dict[str, Any] = {}
        for path, value in coerced.items():
            stored = self._file_overrides.get(path, settings.MISSING)
            active = getattr(self.cfg, settings.BY_PATH[path].attr, None)
            if stored == value:
                # 覆盖层里已经是这个值（可能已生效，也可能还在 pending）：
                # 保存同值不能把它撤掉，否则重启后会回退到 EnvironmentFile。
                targets[path] = stored
            elif value == active:
                # 旧覆盖与当前生效值冲突：撤掉它，别让它下次重启时突然生效。
                targets[path] = settings.MISSING
            else:
                targets[path] = value
        changed = sorted(
            path for path in coerced
            if targets[path] != self._file_overrides.get(path, settings.MISSING)
        )
        if not changed:
            return _receipt(
                "config_set", [],
                {
                    "applied": [],
                    "pending_restart": self._pending_restart(),
                    "overrides_file": str(self.cfg.overrides_path),
                    "config": self._config_entries(),
                    "note": "与当前一致，没有改动",
                },
            )

        previous_pending = set(self._pending_restart())
        live_changed = [
            path for path in changed
            if settings.BY_PATH[path].apply == settings.APPLY_LIVE
        ]
        # 只写改动过的那几项：没改的项不进覆盖层，否则以后改环境变量就压不动它了
        new_file = dict(self._file_overrides)
        new_effective = dict(self._effective_overrides)
        for path in changed:
            if targets[path] is settings.MISSING:
                new_file.pop(path, None)
            else:
                new_file[path] = targets[path]
        for path in live_changed:
            if targets[path] is settings.MISSING:
                new_effective.pop(path, None)
            else:
                new_effective[path] = targets[path]

        # 修改夹爪 TCP 偏置或当前构型 home 位姿时，先在落盘前向运行中 teleop 试推，
        # 避免 teleop 拒绝（Busy / MountMismatch）时覆盖层和内存已被改写。
        tcp_rpc_reply: dict[str, Any] | None = None
        push_tcp = (
            "effector.gripper_tcp_offset" in live_changed
            and self.cfg.effector_kind == "gripper"
            and self._teleop_rpc_active()
        )
        if push_tcp:
            if self.governor.following:
                return self._action_refused(
                    "Busy", "正在遥操跟随中：请松开 grip 后再修改夹爪 TCP 偏置"
                )
            candidate_cfg = self._candidate_config(new_effective, clear_runtime_tcp=True)
            target_offset, _ = candidate_cfg.effective_tcp_offset(new_effective)
            tcp_rpc_reply = await self._call_teleop_rpc(
                {"action": "set_tcp_offset", "tcp_offset": list(target_offset)}
            )
            if tcp_rpc_reply is not None and not tcp_rpc_reply.get("ok"):
                return _receipt_error(
                    str(tcp_rpc_reply.get("code") or "TeleopUpdateFailed"),
                    str(tcp_rpc_reply.get("error") or "teleop 拒绝更新 tcp_offset"),
                )

        home_rpc_reply: dict[str, Any] | None = None
        active_home_setting = self.cfg.home_setting_path()
        push_home = (
            active_home_setting in live_changed
            and self._teleop_rpc_active()
        )
        if push_home:
            candidate_cfg = self._candidate_config(new_effective)
            target_home, _ = candidate_cfg.effective_home_pose(new_effective)
            home_rpc_reply = await self._call_teleop_rpc(
                {
                    "action": "set_home",
                    "home_pose": list(target_home),
                    "mount": self.cfg.teleop_mount,
                    "home_key": self.cfg.home_key(),
                }
            )
            if home_rpc_reply is not None and not home_rpc_reply.get("ok"):
                err_code = str(home_rpc_reply.get("code") or "TeleopUpdateFailed")
                err_msg = str(home_rpc_reply.get("error") or "teleop 拒绝更新 home 位姿")
                self._add_event(
                    "warn",
                    "action_failed",
                    err_msg,
                    {
                        "action": "config.set",
                        "code": err_code,
                        "setting": active_home_setting,
                        "mount": self.cfg.teleop_mount,
                        "home_key": self.cfg.home_key(),
                    },
                )
                return _receipt_error(err_code, err_msg)

        try:
            settings.save_overrides(self.cfg.overrides_path, new_file)
        except OSError as exc:
            return self._action_refused(
                "ConfigWriteFailed",
                f"配置覆盖文件写不进去（{self.cfg.overrides_path}）：{exc}",
            )

        # 落盘成功后才改内存：live 档当场生效，restart 档只进覆盖层（等重启）
        self._file_overrides = new_file
        if live_changed:
            self._effective_overrides = new_effective
            self._apply_live(changed_paths=live_changed)

        teleop_updates: dict[str, bool] = {}
        if push_tcp:
            ok_tcp = bool(tcp_rpc_reply and tcp_rpc_reply.get("ok"))
            teleop_updates["tcp_offset"] = ok_tcp
            if not ok_tcp:
                self._add_event(
                    "warn",
                    "tcp_offset_update_warning",
                    "运行中的 teleop 未响应 tcp_offset 热更新（可能为旧版本或未接入 zenoh）；配置已保存，下次启动 teleop 时生效",
                )
        if push_home:
            ok_home = bool(home_rpc_reply and home_rpc_reply.get("ok"))
            teleop_updates["home_pose"] = ok_home
            if not ok_home:
                self._add_event(
                    "warn",
                    "home_pose_update_warning",
                    "运行中的 teleop 未响应 home 位姿热更新（可能为旧版本或未接入 zenoh）；配置已保存，下次启动 teleop 时生效",
                )

        pending = self._pending_restart()
        newly_pending = [path for path in pending if path not in previous_pending]

        message_text = f"配置已保存：{'、'.join(changed)}"
        if pending:
            message_text += f"；{len(pending)} 项要重启桥才生效"
        self._add_event(
            "info", "config_set", message_text,
            {
                "changed": changed,
                "applied": live_changed,
                "pending_restart": pending,
                **({"newly_pending": newly_pending} if newly_pending else {}),
                **(
                    {"teleop_updated": all(teleop_updates.values())}
                    if teleop_updates
                    else {}
                ),
            },
        )
        result_payload: dict[str, Any] = {
            "changed": changed,
            "applied": live_changed,
            "pending_restart": pending,
            "overrides_file": str(self.cfg.overrides_path),
            "config": self._config_entries(),
        }
        if teleop_updates:
            result_payload["teleop_updated"] = all(teleop_updates.values())
        return _receipt("config_set", [], result_payload)

    async def _action_config_reset(self, message: dict[str, Any]) -> dict[str, Any]:
        paths = message.get("paths")
        if not isinstance(paths, list) or not paths:
            return self._action_refused(
                "BadRequest", "config.reset 需要 paths：要退回配置文件的那几项"
            )
        cleaned: list[str] = []
        for path in paths:
            if not isinstance(path, str) or path not in settings.BY_PATH:
                return self._action_refused(
                    "BadRequest",
                    f"不认识的配置项 {path!r}（认得的见 config.schema）",
                )
            spec = settings.BY_PATH[path]
            if not spec.writable:
                return self._action_refused(
                    "BadRequest", f"{path} 不从页面上改 —— {spec.locked_why}"
                )
            if path not in cleaned:
                cleaned.append(path)
        if self.cfg.overrides_path is None:
            return self._action_refused(
                "ConfigUnavailable",
                "这台桥没有可写的配置覆盖文件（不是从 EnvironmentFile 启动的？）",
            )

        # 只清**还在覆盖层里**的那几项；清一个本来就没覆盖过的键不算改动
        removed = [path for path in cleaned if path in self._overrides_anywhere()]
        new_file = {
            key: value for key, value in self._file_overrides.items()
            if key not in cleaned
        }
        new_effective = {
            key: value for key, value in self._effective_overrides.items()
            if key not in cleaned
        }
        applied = [
            path for path in removed
            if settings.BY_PATH[path].apply == settings.APPLY_LIVE
        ]

        tcp_rpc_reply: dict[str, Any] | None = None
        push_tcp = (
            "effector.gripper_tcp_offset" in applied
            and self.cfg.effector_kind == "gripper"
            and self._teleop_rpc_active()
        )
        if push_tcp:
            if self.governor.following:
                return self._action_refused(
                    "Busy", "正在遥操跟随中：请松开 grip 后再重置夹爪 TCP 偏置"
                )
            candidate_cfg = self._candidate_config(new_effective, clear_runtime_tcp=True)
            target_offset, _ = candidate_cfg.effective_tcp_offset(new_effective)
            tcp_rpc_reply = await self._call_teleop_rpc(
                {"action": "set_tcp_offset", "tcp_offset": list(target_offset)}
            )
            if tcp_rpc_reply is not None and not tcp_rpc_reply.get("ok"):
                return _receipt_error(
                    str(tcp_rpc_reply.get("code") or "TeleopUpdateFailed"),
                    str(tcp_rpc_reply.get("error") or "teleop 拒绝更新 tcp_offset"),
                )

        home_rpc_reply: dict[str, Any] | None = None
        active_home_setting = self.cfg.home_setting_path()
        push_home = (
            active_home_setting in applied
            and self._teleop_rpc_active()
        )
        if push_home:
            candidate_cfg = self._candidate_config(new_effective)
            target_home, _ = candidate_cfg.effective_home_pose(new_effective)
            home_rpc_reply = await self._call_teleop_rpc(
                {
                    "action": "set_home",
                    "home_pose": list(target_home),
                    "mount": self.cfg.teleop_mount,
                    "home_key": self.cfg.home_key(),
                }
            )
            if home_rpc_reply is not None and not home_rpc_reply.get("ok"):
                err_code = str(home_rpc_reply.get("code") or "TeleopUpdateFailed")
                err_msg = str(home_rpc_reply.get("error") or "teleop 拒绝更新 home 位姿")
                self._add_event(
                    "warn",
                    "action_failed",
                    err_msg,
                    {
                        "action": "config.reset",
                        "code": err_code,
                        "setting": active_home_setting,
                        "mount": self.cfg.teleop_mount,
                        "home_key": self.cfg.home_key(),
                    },
                )
                return _receipt_error(err_code, err_msg)

        try:
            settings.save_overrides(self.cfg.overrides_path, new_file)
        except OSError as exc:
            return self._action_refused(
                "ConfigWriteFailed",
                f"配置覆盖文件写不进去（{self.cfg.overrides_path}）：{exc}",
            )

        self._file_overrides = new_file
        self._effective_overrides = new_effective
        if applied:
            self._apply_live(changed_paths=applied)

        teleop_updates: dict[str, bool] = {}
        if push_tcp:
            ok_tcp = bool(tcp_rpc_reply and tcp_rpc_reply.get("ok"))
            teleop_updates["tcp_offset"] = ok_tcp
            if not ok_tcp:
                self._add_event(
                    "warn",
                    "tcp_offset_update_warning",
                    "运行中的 teleop 未响应 tcp_offset 热更新（可能为旧版本或未接入 zenoh）；配置已重置，下次启动 teleop 时生效",
                )
        if push_home:
            ok_home = bool(home_rpc_reply and home_rpc_reply.get("ok"))
            teleop_updates["home_pose"] = ok_home
            if not ok_home:
                self._add_event(
                    "warn",
                    "home_pose_update_warning",
                    "运行中的 teleop 未响应 home 位姿热更新（可能为旧版本或未接入 zenoh）；配置已重置，下次启动 teleop 时生效",
                )

        pending = self._pending_restart()
        self._add_event(
            "info", "config_reset",
            (f"配置已退回环境变量 / 出厂默认：{'、'.join(removed)}"
             if removed else "没有需要退回的覆盖项"),
            {"paths": removed, "applied": applied, "pending_restart": pending},
        )
        result_payload: dict[str, Any] = {
            "applied": applied,
            "pending_restart": pending,
            "overrides_file": str(self.cfg.overrides_path),
            "config": self._config_entries(),
        }
        if teleop_updates:
            result_payload["teleop_updated"] = all(teleop_updates.values())
        return _receipt("config_reset", [], result_payload)

    async def _action_teleop_set_home(self, message: dict[str, Any]) -> dict[str, Any]:
        active_mount = self.cfg.teleop_mount
        active_key = self.cfg.home_key()
        setting_path = self.cfg.home_setting_path(active_key)
        env_var = "TELEOP_SINGLE_Q_HOME" if active_key == "single_q_home" else "TELEOP_Q_HOME"

        if "mount" in message and message["mount"] is not None:
            req_mount = str(message["mount"]).strip()
            if req_mount not in settings.MOUNT_ENV:
                return self._action_refused(
                    "BadRequest",
                    f"未知 mount：{req_mount!r}（仅支持 {' / '.join(settings.MOUNT_ENV)}）",
                )
            if req_mount != active_mount:
                return self._action_refused(
                    "MountMismatch",
                    f"请求构型 {req_mount} 与当前运行构型 {active_mount} 不一致",
                )
        if "home_key" in message and message["home_key"] is not None:
            req_key = str(message["home_key"]).strip()
            if req_key not in ("q_home", "single_q_home"):
                return self._action_refused(
                    "BadRequest",
                    f"未知 home_key：{req_key!r}（仅支持 q_home / single_q_home）",
                )
            if req_key != active_key:
                return self._action_refused(
                    "MountMismatch",
                    f"请求 home_key={req_key} 与当前运行构型 {active_mount}（{active_key}）不一致",
                )

        reset = bool(message.get("reset", False))
        persist = bool(message.get("persist", True))
        if reset:
            canonical = ""
        else:
            raw: Any = None
            found = False
            for key in ("home_pose", "q_home", "pose", "q"):
                if key in message:
                    raw = message[key]
                    found = True
                    break
            if not found:
                return self._action_refused(
                    "BadRequest",
                    "teleop.set_home 需要 home_pose（7 个弧度值）或 reset=true",
                )
            try:
                numbers = settings.parse_home_pose(raw, path=setting_path)
            except settings.SettingsError as exc:
                return self._action_refused("BadRequest", str(exc))
            canonical = "" if not numbers else json.dumps(numbers)

        next_file = dict(self._file_overrides)
        next_effective = dict(self._effective_overrides)
        if reset or (canonical == "" and env_var not in self._base_env):
            next_file.pop(setting_path, None)
            next_effective.pop(setting_path, None)
        else:
            next_file[setting_path] = canonical
            next_effective[setting_path] = canonical

        candidate_cfg = self._candidate_config(next_effective)
        target_pose, target_source = candidate_cfg.effective_home_pose(next_effective)

        teleop_running = self.supervisor.running("teleop") or self.forwarder.subscribed
        teleop_updated = False
        if teleop_running and self.session is not None:
            rpc_reply = await self._call_teleop_rpc(
                {
                    "action": "set_home",
                    "home_pose": list(target_pose),
                    "mount": active_mount,
                    "home_key": active_key,
                }
            )
            if rpc_reply is not None and not rpc_reply.get("ok"):
                err_code = str(rpc_reply.get("code") or "TeleopUpdateFailed")
                err_msg = str(rpc_reply.get("error") or "teleop 拒绝更新 home 位姿")
                self._add_event(
                    "warn",
                    "action_failed",
                    err_msg,
                    {
                        "action": "teleop.set_home",
                        "code": err_code,
                        "setting": setting_path,
                        "mount": active_mount,
                        "home_key": active_key,
                    },
                )
                return _receipt_error(err_code, err_msg)
            teleop_updated = bool(rpc_reply and rpc_reply.get("ok"))

        persisted = False
        if persist and self.cfg.overrides_path is not None:
            try:
                settings.save_overrides(self.cfg.overrides_path, next_file)
            except OSError as exc:
                return self._action_refused(
                    "ConfigWriteFailed",
                    f"配置覆盖文件写不进去（{self.cfg.overrides_path}）：{exc}",
                )
            self._file_overrides = next_file
            persisted = True

        self._effective_overrides = next_effective
        self._apply_live(changed_paths=(setting_path,))

        pending_mount = self._pending_mount()
        pending_home_key = (
            home_key_for_mount(pending_mount) if pending_mount is not None else None
        )
        result_payload: dict[str, Any] = {
            "home_pose": list(target_pose),
            "home_key": active_key,
            "setting": setting_path,
            "mount": active_mount,
            "source": target_source,
            "persisted": persisted,
            "teleop_running": teleop_running,
            "teleop_updated": teleop_updated,
        }
        if pending_mount is not None:
            warning_msg = (
                f"machine.mount 已有待重启更改（{active_mount} -> {pending_mount}）："
                f"本次仅写入当前构型 {setting_path}（{active_key}），"
                f"不会影响重启后的 {pending_mount}（{pending_home_key}）"
            )
            result_payload["pending_mount"] = pending_mount
            result_payload["pending_home_key"] = pending_home_key
            result_payload["warning"] = warning_msg
            self._add_event(
                "warn", "home_pose_pending_mount_warning", warning_msg, result_payload
            )
        if teleop_running and not teleop_updated:
            msg = "运行中的 teleop 未响应 home 位姿热更新（可能为旧版本或未接入 zenoh）；配置已保存，下次启动 teleop 时生效"
            self._add_event("warn", "home_pose_update_warning", msg, result_payload)
            return _receipt_error("TeleopUpdateFailed", msg, result_payload)

        self._add_event(
            "info",
            "home_pose_updated",
            f"已更新 VR 遥操 home 位姿（{active_key}）"
            + ("，已热更新至运行中的 teleop" if teleop_updated else "，下次启动 teleop 生效"),
            result_payload,
        )
        return _receipt("home_pose_updated", [], result_payload)

    def _candidate_config(
        self,
        effective_overrides: dict[str, Any],
        *,
        clear_runtime_tcp: bool = False,
    ) -> Config:
        reference = Config.from_env(self._base_env, overrides=effective_overrides)
        return replace(
            self.cfg,
            teleop_q_home=reference.teleop_q_home,
            teleop_single_q_home=reference.teleop_single_q_home,
            gripper_tcp_offset=reference.gripper_tcp_offset,
            teleop_tcp_offset=(
                reference.teleop_tcp_offset
                if clear_runtime_tcp
                else self.cfg.teleop_tcp_offset
            ),
            teleop_tcp_offset_runtime=(
                False if clear_runtime_tcp else self.cfg.teleop_tcp_offset_runtime
            ),
            teleop_yaml_loaded=(
                self.cfg.teleop_yaml_loaded or reference.teleop_yaml_loaded
            ),
            teleop_yaml_q_home=(
                reference.teleop_yaml_q_home
                if reference.teleop_yaml_loaded
                else self.cfg.teleop_yaml_q_home
            ),
            teleop_yaml_single_q_home=(
                reference.teleop_yaml_single_q_home
                if reference.teleop_yaml_loaded
                else self.cfg.teleop_yaml_single_q_home
            ),
            teleop_yaml_tcp_offset=(
                reference.teleop_yaml_tcp_offset
                if reference.teleop_yaml_loaded
                else self.cfg.teleop_yaml_tcp_offset
            ),
            teleop_yaml_gripper_tcp_offset=(
                reference.teleop_yaml_gripper_tcp_offset
                if reference.teleop_yaml_loaded
                else self.cfg.teleop_yaml_gripper_tcp_offset
            ),
            teleop_yaml_hand_tcp_offset=(
                reference.teleop_yaml_hand_tcp_offset
                if reference.teleop_yaml_loaded
                else self.cfg.teleop_yaml_hand_tcp_offset
            ),
        )

    def _teleop_rpc_active(self) -> bool:
        return bool(
            self.session is not None
            and (self.supervisor.running("teleop") or self.forwarder.subscribed)
        )

    async def _call_teleop_rpc(
        self, payload: dict[str, Any], *, timeout_s: float | None = None
    ) -> dict[str, Any] | None:
        session = self.session
        if session is None:
            return None
        timeout = self._teleop_rpc_timeout_s if timeout_s is None else timeout_s
        topic = protocol.teleop_rpc_topic(self.cfg.zenoh_arm_id)
        encoded = json.dumps(payload, ensure_ascii=False).encode("utf-8")

        def _query() -> dict[str, Any] | None:
            import zenoh

            replies = session.get(
                topic,
                payload=encoded,
                timeout=timeout,
                consolidation=zenoh.QueryConsolidation(zenoh.ConsolidationMode.NONE),
            )
            for reply in replies:
                ok = getattr(reply, "ok", None)
                if ok is None:
                    continue
                try:
                    parsed = json.loads(bytes(ok.payload))
                except (ValueError, TypeError):
                    continue
                if isinstance(parsed, dict):
                    return parsed
            return None

        try:
            return await asyncio.to_thread(_query)
        except Exception as exc:  # noqa: BLE001
            log.warning("遥操运行态 RPC %s 失败：%s", topic, exc)
            return None

    def _overrides_anywhere(self) -> set[str]:
        return set(self._file_overrides) | set(self._effective_overrides)

    def _pending_restart(self) -> list[str]:
        """存了但**还没生效**的项：落盘那份与运行中那份不一致的 restart 档。"""
        pending: list[str] = []
        for spec in settings.SETTINGS:
            if spec.apply != settings.APPLY_RESTART:
                continue
            on_disk = self._file_overrides.get(spec.path, settings.MISSING)
            running = self._effective_overrides.get(spec.path, settings.MISSING)
            if on_disk != running:
                pending.append(spec.path)
        return sorted(pending)

    def _pending_mount(self) -> str | None:
        """若 `machine.mount` 待重启，返回落盘后重启将生效的构型名，否则 None。"""
        if "machine.mount" not in self._pending_restart():
            return None
        if "machine.mount" in self._file_overrides:
            return str(self._file_overrides["machine.mount"])
        cache_key = tuple(sorted(self._file_overrides.items()))
        if getattr(self, "_pending_mount_cache_key", None) != cache_key:
            self._pending_mount_cache_key = cache_key
            self._pending_mount_cache_val = Config.from_env(
                self._base_env, overrides=self._file_overrides
            ).teleop_mount
        return self._pending_mount_cache_val

    def _config_entries(self) -> list[dict[str, Any]]:
        return settings.entries(
            self.cfg,
            self._file_overrides,
            self._effective_overrides,
            self._base_env,
            self._pending_restart(),
        )

    def _apply_live(self, *, changed_paths: Iterable[str] = ()) -> None:
        """把 live 档的值套进运行中的 cfg，并重建受管 teleop 启动命令行。"""
        changed = set(changed_paths)
        reference = Config.from_env(
            self._base_env, overrides=self._effective_overrides
        )
        updates: dict[str, Any] = {
            attr: getattr(reference, attr) for attr in _LIVE_ATTRS
        }
        if "effector.gripper_tcp_offset" in changed:
            updates["teleop_tcp_offset_runtime"] = False
            updates["teleop_tcp_offset"] = reference.teleop_tcp_offset
        self.cfg = replace(self.cfg, **updates)
        new_spec = rebuild_teleop_spec(
            self.cfg,
            base_env=self._base_env,
            effective_overrides=self._effective_overrides,
        )
        if new_spec is not None:
            specs = dict(self.cfg.processes)
            specs["teleop"] = new_spec
            self.cfg = replace(self.cfg, processes=specs)
            self.supervisor.respec({"teleop": new_spec})
        level = getattr(logging, str(self.cfg.log_level).strip().upper(), logging.INFO)
        logging.getLogger().setLevel(level)

    def _link_busy(self) -> str | None:
        """改臂映射前的忙判据：跟随中，或**占着串口 / CAN 口、命令行走真机**的进程还在跑。

        问 `teleop`、`follow_server` 与 `gripper_server`：它们的命令行里有串口 / CAN 口
        （启动那一刻冻下来的）。汇总服务只读轮询、不碰硬件，它那把 `--arm` 里的接口名
        只用于对拍；让它继续跑，下一次拉起时用新映射即可，不该因为它把整张卡锁成不可改。
        """
        if self.governor.following:
            return "遥操"
        for name in ("teleop", "follow_server", GRIPPER_SERVER_PROCESS):
            if self.supervisor.running(name):
                return f"受管进程 {name}"
        return None

    def _action_refused(self, code: str, message: str) -> dict[str, Any]:
        self._add_event("warn", "action_failed", message)
        return _receipt_error(code, message)

    async def _ensure_processes(
        self, *, viewer: str | None = None, record: bool = False
    ) -> tuple[list[str], list[dict[str, str]]]:
        """teleop.start 时把链路需要的进程拉起来（只在配了命令时生效）。

        返回 `(started, failures)`：`started` 是这次真的拉起来的；`failures` 是没起来
        的进程及原话。**失败不能只记事件** —— `teleop.start` 的回执要如实带上它，
        否则上位机只能看到"点了没反应"（issue #27）。

        `viewer` 只作用于**本次拉起**的 teleop：把命令行里 `--viewer` 的值换掉
        （见 `replace_viewer`），不改配置里的那份。进程已经在跑时不重启它 ——
        窗口是启动那一刻决定的。
        """
        started: list[str] = []
        failures: list[dict[str, str]] = []
        avoid_telemetry: set[tuple[str, int]] = {
            (_norm_loopback(self.cfg.bridge_host), self.cfg.bridge_port),
            (_norm_loopback(self.cfg.teleop_host), self.cfg.teleop_port),
            (_norm_loopback(self.cfg.follow_host), self.cfg.follow_port),
        }
        for ep in self._active_telemetry_endpoints.values():
            try:
                ep_h, ep_p = parse_endpoint(ep, 0)
                if ep_p > 0:
                    avoid_telemetry.add((_norm_loopback(ep_h), ep_p))
            except ValueError:
                pass

        # 先跟随服务，再夹爪服务，再状态汇总，最后 teleop 和独立末端节点：
        # * teleop 真机客户端启动即连 9001，所以等 9001 真的在听了再拉 teleop；
        # * gripper_server 先于 status_aggregator 与 effector 拉起，避免 9003 拒连刷屏，
        #   且已在跑时仍再检查一次使能态（松弛则发一次 open）。
        for name in (
            "follow_server",
            GRIPPER_SERVER_PROCESS,
            "status_aggregator",
            "teleop",
            "effector",
        ):
            if not self.supervisor.configured(name):
                continue
            was_running = self.supervisor.running(name)
            if was_running and name != GRIPPER_SERVER_PROCESS:
                continue
            spec = self.cfg.processes.get(name)
            argv: tuple[str, ...] | None = None
            env_overrides: dict[str, str] | None = None
            telemetry_ep: str | None = None
            if name == "teleop" and viewer is not None and spec is not None:
                argv = replace_viewer(spec.argv, viewer)
            if record and spec is not None:
                base_argv = argv if argv is not None else spec.argv
                base_spec = replace(spec, argv=base_argv)
                try:
                    if name == "follow_server":
                        existing = option_value(base_argv, "--telemetry-tcp")
                        resolved = existing or _resolve_telemetry_endpoint(
                            self.cfg.follow_telemetry_tcp,
                            explicit=self.cfg.follow_telemetry_tcp_explicit,
                            avoid=avoid_telemetry,
                        )
                        argv, env_overrides, telemetry_ep = with_follow_telemetry(
                            base_spec,
                            resolved,
                            arm_side=self.cfg.arm_side,
                            arm_id=self.cfg.zenoh_arm_id,
                        )
                    elif name == "teleop":
                        existing = option_value(base_argv, "--joint-tcp")
                        resolved = existing or _resolve_telemetry_endpoint(
                            self.cfg.teleop_telemetry_tcp,
                            explicit=self.cfg.teleop_telemetry_tcp_explicit,
                            avoid=avoid_telemetry,
                        )
                        argv, env_overrides, telemetry_ep = with_teleop_telemetry(
                            base_spec, resolved
                        )
                except (ValueError, RuntimeError) as exc:
                    failures.append({"process": name, "error": str(exc)})
                    continue

            reply = await self._start_process(
                name,
                argv=argv,
                env_overrides=env_overrides,
                telemetry_endpoint=telemetry_ep,
            )
            if not reply.get("ok"):
                failures.append({"process": name,
                                 "error": str(reply.get("error") or "启动失败")})
                continue
            if not was_running and self.supervisor.running(name):
                started.append(name)
            if name == "follow_server":
                await self._wait_for_port(
                    self.cfg.follow_host,
                    self.cfg.follow_port,
                    8.0,
                    alive=lambda: self.supervisor.running("follow_server"),
                )
        return started, failures

    async def _wait_for_port(
        self,
        host: str,
        port: int,
        timeout_s: float,
        *,
        alive: Callable[[], bool] | None = None,
    ) -> bool:
        """等某个 TCP 端口能连上；连不上也只是告警，不拦后续启动。

        探针连上就断，跟随服务会为此打一行"客户端接入/断开"——它本来就不因客户端断开
        改变跟随状态（见 follow.py 模块注释），所以是无害的。

        `alive` 用来在进程已经退出时提前放弃，别白等满超时。
        """
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            if alive is not None and not alive():
                log.error("跟随服务进程已退出，不再等 %s:%d", host, port)
                return False
            try:
                _, writer = await asyncio.wait_for(
                    asyncio.open_connection(host, port), timeout=0.5
                )
            except (OSError, asyncio.TimeoutError):
                await asyncio.sleep(0.1)
                continue
            writer.close()
            try:
                await writer.wait_closed()
            except Exception:  # noqa: BLE001
                pass
            return True
        log.warning("跟随服务 %s:%d 在 %.1fs 内没就绪，仍继续启动 teleop",
                    host, port, timeout_s)
        return False

    def _gripper_endpoint(self) -> tuple[str, int]:
        spec = self.cfg.processes.get(GRIPPER_SERVER_PROCESS)
        host = ""
        port = 0
        if spec is not None:
            host = option_value(spec.argv, "--host") or ""
            raw_port = option_value(spec.argv, "--port")
            if raw_port:
                try:
                    parsed_port = int(raw_port)
                    if 0 < parsed_port <= 65535:
                        port = parsed_port
                except ValueError:
                    pass
        if not port or not host:
            fallback = self.cfg.gripper_endpoint or self.cfg.effector_remote or ""
            fb_host, fb_port = parse_endpoint(fallback, DEFAULT_GRIPPER_PORT)
            if not host:
                host = fb_host
            if not port:
                port = fb_port
        return _norm_loopback(host), port

    async def _gripper_request(
        self,
        host: str,
        port: int,
        cmd: dict[str, Any],
        *,
        timeout_s: float = 1.0,
    ) -> dict[str, Any]:
        reader, writer = await asyncio.wait_for(
            asyncio.open_connection(host, port), timeout=timeout_s
        )
        try:
            writer.write((json.dumps(cmd) + "\n").encode("utf-8"))
            await asyncio.wait_for(writer.drain(), timeout=timeout_s)
            raw = await asyncio.wait_for(reader.readline(), timeout=timeout_s)
        finally:
            writer.close()
            try:
                await writer.wait_closed()
            except Exception:  # noqa: BLE001
                pass
        if not raw:
            raise ConnectionError("夹爪服务无响应")
        data = json.loads(raw.decode("utf-8", errors="replace"))
        if not isinstance(data, dict):
            raise ValueError(f"夹爪服务返回非法 JSON：{data!r}")
        return data

    def _gripper_exit_error(self) -> str:
        detail = self.supervisor.details().get(GRIPPER_SERVER_PROCESS, {})
        return str(
            detail.get("last_error")
            or f"进程已退出（code={detail.get('exit_code')}）"
        )

    async def _ensure_gripper_ready(self) -> tuple[bool, str | None]:
        """等 gripper_server 端口就绪并确认 enabled=True；若松弛则发一次 open。"""
        host, port = self._gripper_endpoint()
        deadline = time.monotonic() + self._gripper_ready_timeout_s
        last_resp: dict[str, Any] | None = None

        while time.monotonic() < deadline:
            self.supervisor.refresh()
            if not self.supervisor.running(GRIPPER_SERVER_PROCESS):
                return False, self._gripper_exit_error()
            try:
                last_resp = await self._gripper_request(
                    host, port, {"cmd": "status"}, timeout_s=0.5
                )
                break
            except (OSError, asyncio.TimeoutError, ValueError, json.JSONDecodeError):
                await asyncio.sleep(0.1)

        if last_resp is None:
            self.supervisor.refresh()
            if not self.supervisor.running(GRIPPER_SERVER_PROCESS):
                return False, self._gripper_exit_error()
            err = f"夹爪服务 {host}:{port} 在 {self._gripper_ready_timeout_s:.1f}s 内未就绪"
            self.supervisor.set_error(GRIPPER_SERVER_PROCESS, err)
            return False, err

        if last_resp.get("enabled") is True:
            self.supervisor.set_error(GRIPPER_SERVER_PROCESS, None)
            return True, None

        settle_deadline = time.monotonic() + self._gripper_settle_s
        while time.monotonic() < settle_deadline:
            await asyncio.sleep(0.1)
            self.supervisor.refresh()
            if not self.supervisor.running(GRIPPER_SERVER_PROCESS):
                return False, self._gripper_exit_error()
            try:
                last_resp = await self._gripper_request(
                    host, port, {"cmd": "status"}, timeout_s=0.5
                )
            except (OSError, asyncio.TimeoutError, ValueError, json.JSONDecodeError):
                continue
            if last_resp.get("enabled") is True:
                self.supervisor.set_error(GRIPPER_SERVER_PROCESS, None)
                return True, None

        open_err = ""
        try:
            open_resp = await self._gripper_request(
                host, port, {"cmd": "open"}, timeout_s=1.0
            )
            last_resp = open_resp
            if open_resp.get("enabled") is True:
                self.supervisor.set_error(GRIPPER_SERVER_PROCESS, None)
                return True, None
        except (OSError, asyncio.TimeoutError, ValueError, json.JSONDecodeError) as exc:
            open_err = str(exc)
            self.supervisor.refresh()
            if not self.supervisor.running(GRIPPER_SERVER_PROCESS):
                return False, self._gripper_exit_error()

        pinged = False
        enable_deadline = time.monotonic() + self._gripper_enable_timeout_s
        while time.monotonic() < enable_deadline:
            await asyncio.sleep(0.15)
            self.supervisor.refresh()
            if not self.supervisor.running(GRIPPER_SERVER_PROCESS):
                return False, self._gripper_exit_error()
            try:
                last_resp = await self._gripper_request(
                    host, port, {"cmd": "status"}, timeout_s=0.5
                )
            except (OSError, asyncio.TimeoutError, ValueError, json.JSONDecodeError):
                continue
            if last_resp.get("enabled") is True:
                self.supervisor.set_error(GRIPPER_SERVER_PROCESS, None)
                return True, None
            if not pinged and last_resp.get("fresh") is False:
                pinged = True
                try:
                    ping_resp = await self._gripper_request(
                        host, port, {"cmd": "ping"}, timeout_s=0.5
                    )
                    last_resp = ping_resp
                    if ping_resp.get("enabled") is True:
                        self.supervisor.set_error(GRIPPER_SERVER_PROCESS, None)
                        return True, None
                except (OSError, asyncio.TimeoutError, ValueError, json.JSONDecodeError):
                    pass

        parts: list[str] = []
        if last_resp:
            for key in ("error", "fault_code", "error_code"):
                val = last_resp.get(key)
                if val not in (None, "", 0):
                    parts.append(f"{key}={val}")
            if last_resp.get("fresh") is False:
                parts.append("fresh=False")
        elif open_err:
            parts.append(open_err)
        suffix = f"（{', '.join(parts)}）" if parts else ""
        err = f"夹爪未使能{suffix}"
        self.supervisor.set_error(GRIPPER_SERVER_PROCESS, err)
        return False, err

    async def _start_process(
        self,
        name: str,
        *,
        argv: tuple[str, ...] | None = None,
        env_overrides: dict[str, str] | None = None,
        telemetry_endpoint: str | None = None,
    ) -> dict[str, Any]:
        spec = self.cfg.processes.get(name)
        effective_argv = argv if argv is not None else (spec.argv if spec is not None else ())
        if spec is not None and "--real" in effective_argv:
            self._add_event(
                "warn", "teleop_real_warning",
                "启动 teleop 已接真机桥接（--real）：按住 grip 将以当前关节姿态锚定并驱动真机（A 键回零），"
                "请确认机械臂已上电、工作区无人、急停在手",
                {"process": name},
            )
        reply = await self.supervisor.start(
            name, argv=argv, env_overrides=env_overrides
        )
        ok = bool(reply.get("ok"))
        if ok and name == GRIPPER_SERVER_PROCESS:
            ready, err = await self._ensure_gripper_ready()
            if not ready:
                alive = self.supervisor.running(name)
                failed = {
                    **reply,
                    "ok": False,
                    "name": name,
                    "error": err or "夹爪服务未就绪",
                }
                self._add_event(
                    "warn" if alive else "danger",
                    "gripper_not_enabled" if alive else "process_start_failed",
                    (
                        f"进程 {name} 已运行但未就绪：{failed['error']}"
                        if alive
                        else f"进程 {name} 启动失败：{failed['error']}"
                    ),
                    {"process": name, **{k: v for k, v in failed.items() if k not in ("ok", "name")}},
                )
                return failed
        if ok and not reply.get("already_running"):
            detected_ep = telemetry_endpoint
            if not detected_ep:
                if name == "teleop":
                    detected_ep = option_value(effective_argv, "--joint-tcp")
                elif name == "follow_server":
                    detected_ep = option_value(effective_argv, "--telemetry-tcp")
            if detected_ep:
                self._active_telemetry_endpoints[name] = detected_ep
            else:
                self._active_telemetry_endpoints.pop(name, None)
        result = {"name": name, **reply}
        self._add_event(
            "info" if ok else "danger",
            "process_started" if ok else "process_start_failed",
            (f"进程 {name} 已启动" if ok else f"进程 {name} 启动失败：{reply.get('error')}"),
            {"process": name, **{k: v for k, v in reply.items() if k != "ok"}},
        )
        return result

    async def _stop_process(self, name: str) -> dict[str, Any]:
        reply = await self.supervisor.stop(name)
        ok = bool(reply.get("ok"))
        if ok:
            self._active_telemetry_endpoints.pop(name, None)
        result = {"name": name, **reply}
        self._add_event(
            "info" if ok else "danger",
            "process_stopped" if ok else "process_stop_failed",
            (f"进程 {name} 已停止" if ok else f"进程 {name} 停止失败：{reply.get('error')}"),
            {"process": name, **{k: v for k, v in reply.items() if k != "ok"}},
        )
        return result

    async def _wait_for_teleop(self, timeout_s: float) -> bool:
        """等 teleop 订上帧话题。

        pub/sub 没有"连接"事件，但发布者知道自己有没有匹配的订阅者 —— 这就是
        `TeleopForwarder.connected` 的等价物。这一步不能省：帧发出去没人接，
        而跟随服务那边已经收到 `start` 了，正是 commit 6871570 修的那个抢跑。
        """
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            if self.forwarder.subscribed:
                return True
            await asyncio.sleep(0.1)
        return self.forwarder.subscribed

    def _on_process_exit(self, name: str, code: int | None, expected: bool) -> None:
        self._active_telemetry_endpoints.pop(name, None)
        if name == RECORDER_PROCESS:
            if not expected:
                tail = _tail_log(self.cfg.process_log_dir / f"{RECORDER_PROCESS}.log")
                detail = f"code={code}" + (f"；{tail}" if tail else "")
                self._recording_error = f"录制进程意外退出（{detail}）"
                self._add_event(
                    "danger",
                    "recording_crashed",
                    f"关节遥测录制意外退出（{detail}）",
                    {
                        "process": name,
                        "exit_code": code,
                        "path": (
                            str(self._recording_path)
                            if self._recording_path is not None
                            else None
                        ),
                    },
                )
            return
        if expected:
            self._add_event("info", "process_exited", f"进程 {name} 已退出（code={code}）")
        else:
            extra = ""
            payload: dict[str, Any] = {"process": name, "exit_code": code}
            if name == GRIPPER_SERVER_PROCESS:
                tail = _tail_log(
                    self.cfg.process_log_dir / f"{GRIPPER_SERVER_PROCESS}.log",
                    max_lines=2,
                )
                if tail:
                    self.supervisor.set_error(name, f"退出码 {code}：{tail}")
                    extra = f"（{tail}）"
                    payload["log_tail"] = tail
            self._add_event(
                "danger", "process_crashed",
                f"进程 {name} 意外退出（code={code}）{extra}；本服务不会自动重启它",
                payload,
            )

    # ── 会话关节遥测自动录制 ────────────────────────────────────────────────
    def _running_telemetry_endpoint(self, name: str) -> str | None:
        if not self.supervisor.running(name):
            return None
        ep = self._active_telemetry_endpoints.get(name)
        if ep:
            return ep
        spec = self.cfg.processes.get(name)
        if spec is None:
            return None
        flag = "--joint-tcp" if name == "teleop" else "--telemetry-tcp"
        return option_value(spec.argv, flag)

    def _collect_telemetry_endpoints(self) -> tuple[str, ...]:
        out: list[str] = []
        for name, explicit_flag, fallback_ep in (
            (
                "teleop",
                self.cfg.teleop_telemetry_tcp_explicit,
                self.cfg.teleop_telemetry_tcp,
            ),
            (
                "follow_server",
                self.cfg.follow_telemetry_tcp_explicit,
                self.cfg.follow_telemetry_tcp,
            ),
        ):
            active = self._running_telemetry_endpoint(name)
            if active and active not in out:
                out.append(active)
            elif (
                not self.supervisor.configured(name)
                and explicit_flag
                and fallback_ep not in out
            ):
                out.append(fallback_ep)
        return tuple(out)

    def _precheck_recording_start(self, record_dir: Path) -> dict[str, Any] | None:
        without_telemetry = [
            name
            for name in ("teleop", "follow_server")
            if self.supervisor.configured(name)
            and self.supervisor.running(name)
            and not self._running_telemetry_endpoint(name)
        ]
        if without_telemetry:
            err_msg = (
                f"进程 {'、'.join(without_telemetry)} 已在未开启遥测端口的状态下运行；"
                "请先停止链路（--ctl down 或 ./scripts/up.sh --stop）再以 --record 重新启动"
            )
            self._recording_enabled = True
            self._recording_error = err_msg
            self._add_event(
                "danger",
                "recording_start_failed",
                err_msg,
                {"processes": without_telemetry},
            )
            return _receipt_error(
                "RecordingUnavailable",
                err_msg,
                {"processes": without_telemetry},
            )

        has_source = (
            self.supervisor.configured("teleop")
            or self.supervisor.configured("follow_server")
            or self.cfg.teleop_telemetry_tcp_explicit
            or self.cfg.follow_telemetry_tcp_explicit
        )
        if not has_source:
            err_msg = (
                "没有可录制的上游遥测源（teleop / follow_server 均未托管，"
                "且未指定 TELEOP_TELEMETRY_TCP / FOLLOW_TELEMETRY_TCP）"
            )
            self._recording_enabled = True
            self._recording_error = err_msg
            self._add_event("danger", "recording_start_failed", err_msg)
            return _receipt_error("RecordingUnavailable", err_msg)

        try:
            t_host, t_port = parse_endpoint(self.cfg.teleop_telemetry_tcp, 0)
            f_host, f_port = parse_endpoint(self.cfg.follow_telemetry_tcp, 0)
            if not (1 <= t_port <= 65535) or not (1 <= f_port <= 65535):
                raise ValueError("遥测端口必须在 1..65535 之间")
        except ValueError as exc:
            err_msg = f"遥测 TCP 地址不合法：{exc}"
            self._recording_enabled = True
            self._recording_error = err_msg
            self._add_event("danger", "recording_start_failed", err_msg)
            return _receipt_error("RecordingStartFailed", err_msg)

        if (
            self.cfg.teleop_telemetry_tcp_explicit
            and self.cfg.follow_telemetry_tcp_explicit
            and (_norm_loopback(t_host), t_port) == (_norm_loopback(f_host), f_port)
        ):
            err_msg = (
                f"TELEOP_TELEMETRY_TCP 与 FOLLOW_TELEMETRY_TCP 端口冲突：{t_host}:{t_port}"
            )
            self._recording_enabled = True
            self._recording_error = err_msg
            self._add_event("danger", "recording_start_failed", err_msg)
            return _receipt_error("RecordingStartFailed", err_msg)

        try:
            resolved_dir = record_dir.expanduser().resolve()
            resolved_dir.mkdir(parents=True, exist_ok=True)
            if not resolved_dir.is_dir() or not os.access(
                resolved_dir, os.W_OK | os.X_OK
            ):
                raise PermissionError(f"目录不可写：{resolved_dir}")
        except OSError as exc:
            err_msg = f"遥测录制目录不可用（{record_dir}）：{exc}"
            self._recording_enabled = True
            self._recording_error = err_msg
            self._add_event("danger", "recording_start_failed", err_msg)
            return _receipt_error("RecordingStartFailed", err_msg)

        probe_spec = build_recorder_spec(
            self.cfg, resolved_dir / "probe.jsonl", (self.cfg.teleop_telemetry_tcp,)
        )
        if probe_spec is None or (
            probe_spec.kind == KIND_RECORDER
            and probe_spec.probe_script
            and not Path(probe_spec.probe_script).is_file()
        ):
            missing = (
                probe_spec.probe_script
                if probe_spec is not None and probe_spec.probe_script
                else "joint_telemetry_tool.py"
            )
            err_msg = f"找不到关节遥测录制脚本：{missing}"
            self._recording_enabled = True
            self._recording_error = err_msg
            self._add_event("danger", "recording_start_failed", err_msg)
            return _receipt_error("RecordingStartFailed", err_msg)

        return None

    def _next_recording_path(self, target_dir: Path) -> Path:
        resolved_dir = target_dir.expanduser().resolve()
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        candidate = resolved_dir / f"joints_{stamp}.jsonl"
        suffix = 2
        while candidate.exists() or candidate == self._recording_path:
            candidate = resolved_dir / f"joints_{stamp}_{suffix}.jsonl"
            suffix += 1
        return candidate

    async def _start_recording(
        self, target_dir: Path, endpoints: tuple[str, ...]
    ) -> tuple[bool, str | None]:
        if not endpoints:
            return False, "没有可用的上游遥测 TCP 端点"
        out_path = self._next_recording_path(target_dir)
        rec_spec = build_recorder_spec(self.cfg, out_path, endpoints)
        if rec_spec is None:
            return False, "无法构造遥测录制进程命令"

        self.supervisor.respec({RECORDER_PROCESS: rec_spec})
        reply = await self.supervisor.start(RECORDER_PROCESS)
        if not reply.get("ok"):
            return False, str(reply.get("error") or "启动录制进程失败")

        log_path = self.cfg.process_log_dir / f"{RECORDER_PROCESS}.log"
        deadline = time.monotonic() + 3.0
        file_ready = False
        while time.monotonic() < deadline:
            self.supervisor.refresh()
            if not self.supervisor.running(RECORDER_PROCESS):
                break
            if out_path.is_file():
                file_ready = True
                break
            await asyncio.sleep(0.05)

        if file_ready:
            await asyncio.sleep(0.1)
            self.supervisor.refresh()

        if not file_ready or not self.supervisor.running(RECORDER_PROCESS):
            if self.supervisor.running(RECORDER_PROCESS):
                await self.supervisor.stop(RECORDER_PROCESS, timeout_s=2.0)
            if out_path.is_file():
                try:
                    if out_path.stat().st_size == 0:
                        out_path.unlink()
                except OSError:
                    pass
            tail = _tail_log(log_path)
            reason = (
                self._recording_error
                or (f"录制进程退出：{tail}" if tail else "录制进程未保持运行或未创建输出文件")
            )
            return False, reason

        self._recording_enabled = True
        self._recording_path = out_path
        self._recording_endpoints = endpoints
        self._recording_error = None
        self._recording_upstreams = {
            name
            for name in ("teleop", "follow_server")
            if self.supervisor.running(name)
        }
        self._add_event(
            "info",
            "recording_started",
            f"关节遥测录制已启动：{out_path}",
            {
                "path": str(out_path),
                "endpoints": list(endpoints),
                "pid": reply.get("pid"),
            },
        )
        return True, None

    async def _stop_recording(self, *, reason: str) -> dict[str, Any] | None:
        self.supervisor.refresh()
        if not self.supervisor.configured(RECORDER_PROCESS):
            return None
        if not self.supervisor.running(RECORDER_PROCESS):
            self._recording_upstreams.clear()
            return None
        path = self._recording_path
        reply = await self.supervisor.stop(RECORDER_PROCESS, timeout_s=5.0)
        self._recording_upstreams.clear()
        ok = bool(reply.get("ok"))
        if ok:
            self._add_event(
                "info",
                "recording_stopped",
                f"关节遥测录制已保存：{path}（{reason}）",
                {
                    "path": str(path) if path is not None else None,
                    "reason": reason,
                    "forced": bool(reply.get("forced")),
                },
            )
        else:
            err = str(reply.get("error") or "停止录制失败")
            self._recording_error = err
            self._add_event(
                "danger",
                "recording_crashed",
                f"关节遥测录制停止失败：{err}",
                {"path": str(path) if path is not None else None, "reason": reason},
            )
        return reply

    def _recording_state(self) -> dict[str, Any]:
        active = self.supervisor.running(RECORDER_PROCESS)
        sup_status = self.supervisor.statuses().get(RECORDER_PROCESS)
        if active:
            status = "running"
        elif self._recording_error:
            status = sup_status if sup_status == "crashed" else "failed"
        elif self._recording_path is not None:
            status = "stopped"
        elif self._recording_enabled:
            status = "idle"
        else:
            status = "disabled"
        return {
            "enabled": bool(self._recording_enabled or active),
            "active": active,
            "status": status,
            "path": (
                str(self._recording_path)
                if self._recording_path is not None
                else None
            ),
            "endpoints": list(self._recording_endpoints),
            "error": self._recording_error,
        }

    # ── 状态快照（DESIGN 4.1） ──────────────────────────────────────────────
    def snapshot(self) -> dict[str, Any]:
        now_mono = time.monotonic()
        now_wall_ms = int(time.time() * 1000)
        metrics = self.metrics
        age = metrics.age_ms(now_mono)
        online = age is not None and age <= self.cfg.frame_warn_ms
        latency = metrics.latency_ms()
        arm_state = self.follow.state
        owner = "vr" if (self.governor.following or arm_state in MANAGED_ARM_STATES) else "none"

        processes: dict[str, str] = {}
        for name in PROCESS_NAMES:
            if self.supervisor.configured(name):
                processes[name] = self.supervisor.statuses().get(name, "unknown")
            else:
                processes[name] = "unknown"
        if self.supervisor.configured("effector"):
            processes["effector"] = self.supervisor.statuses().get("effector", "unknown")
        if self.supervisor.configured(GRIPPER_SERVER_PROCESS):
            processes[GRIPPER_SERVER_PROCESS] = self.supervisor.statuses().get(
                GRIPPER_SERVER_PROCESS, "unknown"
            )

        record = self.manifest.record_for(self.cfg)
        eff_record = self.manifest.effector(self.cfg.zenoh_arm_id)
        gripper_device = (
            eff_record.device
            if (eff_record is not None and eff_record.kind == "gripper")
            else ""
        )
        eff_tcp, eff_tcp_source = self.cfg.effective_tcp_offset(self._effective_overrides)
        grip_tcp = self.cfg.effective_gripper_tcp_offset()
        eff_home, eff_home_source = self.cfg.effective_home_pose(self._effective_overrides)
        q_home, q_home_source = self.cfg.home_pose_for_key(
            "q_home", self._effective_overrides
        )
        single_q_home, single_q_home_source = self.cfg.home_pose_for_key(
            "single_q_home", self._effective_overrides
        )
        return {
            "ts": now_wall_ms,
            # 话题中段就是臂身份；上位机按它把一份快照分到对应那条臂（双臂时一条订阅
            # 收多条流）。单臂部署也要发 —— 上位机不从话题自己猜。
            "arm_id": self.cfg.zenoh_arm_id,
            "bridge": {
                "online": True,
                "version": __version__,
                "uptime_s": round(now_mono - self.started_mono, 1),
                "forward_cost_ms": _round(metrics.forward_cost.mean),
                "forward_cost_last_ms": _round(metrics.forward_cost.last),
                "forward_cost_max_ms": _round(metrics.forward_cost.max),
                "clients": {
                    "headset": self.headset.clients,
                    "status": self.hub.clients,
                },
                "teleop_connected": self.forwarder.subscribed,
                # 桥这一侧的事实：这台机器接真机还是只跑仿真。页面用它把"真机 / 仿真"
                # 说成一件确定的事，而不是从"臂连上了"猜。用配置**意图**
                # （`teleop_real`）而不是受管进程的 argv：没托管 teleop 时（外部起的）
                # 也要说得出来。
                "real": self.cfg.teleop_real,
            },
            "headset": {
                "online": online,
                "connected": self.headset.headset_connected,
                "fps": round(metrics.fps(), 1),
                "latency_ms": _round(latency),
                "latency_estimated": metrics.latency.estimated,
                "last_frame_age_ms": _round(age, ndigits=1),
                "following": self.governor.following,
                "grip": self.governor.grip_held,
                "tracked": bool(metrics.last_info and metrics.last_info.tracked),
                # 头显最近一次报的 `recenter` 计数器与"尚未重新握持"的待办状态。
                "recenter": self.governor.recenter,
                "recenter_pending": self.governor.recenter_pending,
                "frames": metrics.frames,
                "bad_frames": metrics.bad_frames,
                "frames_forwarded": metrics.frames_forwarded,
                "frames_dropped": metrics.frames_dropped,
                "frames_blocked": metrics.frames_blocked,
                "last_frame_ts": (
                    int(metrics.last_info.ts_ms)
                    if metrics.last_info and metrics.last_info.ts_ms
                    else None
                ),
            },
            "arm": {
                # ── 身份与去处（上位机 VR 页的臂映射卡读这一段） ──────────────
                "side": record.side if record is not None else "",
                "device": record.device if record is not None else "",
                "gripper": gripper_device,
                "device_source": record.source if record is not None else "",
                "device_confirmed_at": (
                    record.confirmed_at if record is not None else None
                ),
                "follow": self.cfg.follow_endpoint,
                # 控制通道自述：桥发出去的命令有没有被接住（**不是**下游的状态 ——
                # 真机状态走上游汇总服务的 `vr_arm` / `vr_grip`）。
                "commands": {
                    "requests": self.follow.requests,
                    "failures": self.follow.failures,
                    "last_ok_age_ms": _round(
                        self.follow.last_ok_age_ms(now_mono), ndigits=1
                    ),
                    "error": self.follow.last_error,
                },
                # ── 旧字段（老版本上位机读；新页面不再从快照读真机状态） ──────
                "source": self.cfg.arm_source,
                "q": self.follow.q,
                "state": arm_state,
                "fault": self.follow.fault,
                "connected": self.follow.connected,
                "last_ok_age_ms": _round(self.follow.last_ok_age_ms(now_mono), ndigits=1),
                "error": self.follow.last_error,
            },
            "effector": {
                "kind": self.cfg.effector_kind,
                "driver": (
                    self.cfg.effector_driver
                    or (self.cfg.effector_kind if self.cfg.effector_kind != "none" else None)
                ),
                "remote": self.cfg.effector_remote or None,
                "managed": self.supervisor.configured("effector"),
                "gripper_managed": self.supervisor.configured(GRIPPER_SERVER_PROCESS),
                "status": self.supervisor.statuses().get("effector", "disabled"),
                "tcp_offset": list(eff_tcp),
                "tcp_offset_source": eff_tcp_source,
                "gripper_tcp_offset": list(grip_tcp) if grip_tcp is not None else None,
            },
            "teleop": {
                "mount": self.cfg.teleop_mount,
                "pending_mount": self._pending_mount(),
                "home_key": self.cfg.home_key(),
                "home_setting": self.cfg.home_setting_path(),
                "home_pose": list(eff_home),
                "home_pose_source": eff_home_source,
                "home_pose_default": list(self.cfg.default_home_pose()),
                "q_home": list(q_home),
                "q_home_source": q_home_source,
                "single_q_home": list(single_q_home),
                "single_q_home_source": single_q_home_source,
                "tcp_offset": list(eff_tcp),
            },
            "processes": processes,
            "processes_detail": self.supervisor.details(),
            "recording": self._recording_state(),
            "owner": owner,
            "fallback": {
                "active": self.governor.fallback_active,
                "reason": self.governor.fallback_reason,
                "guard_enabled": self.cfg.fallback_enabled,
            },
            "link": {
                "state": self.governor.state.value,
                "enabled": self.governor.enabled,
                "forward_enabled": self._forward_enabled,
                "rearm_required": self.governor.rearm_required,
                "recenter_required": self.governor.recenter_pending,
                "recenter_count": self.governor.recenter_count,
                "warn_ms": self.cfg.frame_warn_ms,
                "fallback_ms": self.cfg.frame_fallback_ms,
            },
            # zenoh 那一段的自述也进快照：上位机装的是"我这条订阅通不通"，
            # 而它看不到自己的对端 —— 桥这边替它说清楚。
            "zenoh": self._zenoh_state(),
            "events": self.events.drain(now_wall_ms=now_wall_ms),
        }

    def health(self) -> dict[str, Any]:
        now_mono = time.monotonic()
        age = self.metrics.age_ms(now_mono)
        return {
            "ok": True,
            "version": __version__,
            "ts": int(time.time() * 1000),
            "uptime_s": round(now_mono - self.started_mono, 1),
            "headset_online": bool(age is not None and age <= self.cfg.frame_warn_ms),
            "following": self.governor.following,
            "state": self.governor.state.value,
            "fallback": self.governor.fallback_active,
            "teleop_connected": self.forwarder.subscribed,
            "arm_source": self.cfg.arm_source,
            "processes": {
                k: v
                for k, v in self.supervisor.statuses().items()
                if k != RECORDER_PROCESS
            },
            "recording": self._recording_state(),
            "zenoh": self._zenoh_state(),
        }

    def _zenoh_state(self) -> dict[str, Any]:
        """zenoh 那一段的自述，进快照也进 `/healthz`。

        `/healthz` 是 zenoh 挂了以后**唯一还活着**的带外通道（它走头显那个 HTTP 口），
        所以这段必须如实 —— 不然"桥活着但 zenoh 没起来"这件事只有在能看 zenoh 的
        时候才看得见，而那正是看不见的时候。
        """
        return {
            "ready": self.session is not None,
            "arm_id": self.cfg.zenoh_arm_id,
            "frame_topic": protocol.frame_topic(self.cfg.zenoh_arm_id),
            "status_topic": protocol.status_topic(self.cfg.zenoh_arm_id),
            "rpc_topic": protocol.rpc_topic(self.cfg.zenoh_arm_id),
            "teleop_subscribed": self.forwarder.subscribed,
            "queue_pending": self.forwarder.pending,
            "studio": self.hub.state(),
            "error": self.zenoh_error,
        }

    # ── 内部 ────────────────────────────────────────────────────────────────
    def _add_event(
        self,
        level: str,
        code: str,
        message: str,
        data: dict[str, Any] | None = None,
    ) -> None:
        self.events.add(
            level, code, message, data,
            now_wall_ms=int(time.time() * 1000),
            now_mono=time.monotonic(),
        )
        log_fn = {"danger": log.error, "warn": log.warning}.get(level, log.info)
        log_fn("[%s] %s", code, message)

    def _log_startup(self) -> None:
        cfg = self.cfg
        log.info("litearm-vr-bridge %s 启动", __version__)
        log.info("  头显入口      ws://%s:%d", cfg.bridge_host, cfg.bridge_port)
        log.info("  zenoh         %s", describe(cfg))
        log.info("  帧话题        %s（等 teleop 订阅；队满丢帧并计数）",
                 protocol.frame_topic(cfg.zenoh_arm_id))
        log.info("  状态/动作话题 %s / %s",
                 protocol.status_topic(cfg.zenoh_arm_id),
                 protocol.rpc_topic(cfg.zenoh_arm_id))
        log.info("  跟随服务      %s（start/hold/latch/stop/ping）", cfg.follow_endpoint)
        log.info("  阈值          告警 %.0f ms / 兜底 hold %.0f ms（%s）",
                 cfg.frame_warn_ms, cfg.frame_fallback_ms,
                 "开" if cfg.fallback_enabled else "关")
        log.info("  真机状态来源  %s", cfg.arm_source)
        if cfg.record_telemetry:
            log.info(
                "  会话遥测录制  开（输出目录 %s）",
                (cfg.record_dir or cfg.process_log_dir),
            )
        for name, spec in cfg.processes.items():
            log.info("  受管进程      %s → %s", name, spec.label())
        log.warning("本服务不做逆解、不驱动机械臂；兜底只会下发 hold/stop，绝不 movej/home")


def _norm_loopback(host: str) -> str:
    cleaned = (host or "").strip().lower()
    if cleaned in ("", "localhost", "0.0.0.0", "::", "[::]", "*"):
        return "127.0.0.1"
    return cleaned


def _port_bindable(host: str, port: int) -> bool:
    check_host = _norm_loopback(host)
    try:
        with socket.create_connection((check_host, port), timeout=0.15):
            return False
    except OSError:
        pass
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            sock.bind((host, port))
        return True
    except OSError:
        return False


def _resolve_telemetry_endpoint(
    endpoint: str,
    *,
    explicit: bool,
    avoid: set[tuple[str, int]],
) -> str:
    host, port = parse_endpoint(endpoint, 0)
    if port <= 0 or port > 65535:
        raise ValueError(f"遥测端口非法: {endpoint!r}")
    bind_host = "127.0.0.1" if host in ("", "localhost") else host
    norm_key = (_norm_loopback(bind_host), port)
    if norm_key not in avoid and _port_bindable(bind_host, port):
        avoid.add(norm_key)
        return format_endpoint(host or "127.0.0.1", port)
    if explicit:
        raise RuntimeError(f"遥测 TCP 端口不可绑定或已被占用：{endpoint}")
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        sock.bind((bind_host, 0))
        free_port = int(sock.getsockname()[1])
    avoid.add((_norm_loopback(bind_host), free_port))
    return format_endpoint(host or "127.0.0.1", free_port)


def _tail_log(path: Path, *, max_lines: int = 4) -> str:
    try:
        text = path.read_text(encoding="utf-8", errors="replace").strip()
    except OSError:
        return ""
    if not text:
        return ""
    lines = [ln.strip() for ln in text.splitlines() if ln.strip()]
    return " | ".join(lines[-max_lines:])


def _receipt(
    code: str, commands: list[dict[str, Any]], result: dict[str, Any] | None = None
) -> dict[str, Any]:
    """动作回执的形状，对齐 `litearm-server` 的 `RpcReply`（多一个 `code` 便于码表）。

    `commands` 里是这次动作实际下发给跟随服务的每一条及其结果 —— **`ok` 取自它们**，
    不是"桥收到了就算成功"。急停要停的是机械臂，回执得说到那一步。
    """
    payload: dict[str, Any] = {"commands": commands} if commands else {}
    if result:
        payload.update(result)
    if all(c.get("ok") for c in commands):
        return {"ok": True, "code": code, "result": payload}
    return {
        "ok": False,
        "code": f"{code}_failed",
        "result": payload,
        "error": {
            "type": "UpstreamRefused",
            "message": "跟随服务不可达或拒绝",
            "details": payload,
        },
    }


def _receipt_error(
    code: str, message: str, details: dict[str, Any] | None = None
) -> dict[str, Any]:
    """动作回执（没走到下游就失败了：参数不对、未知动作、正在退出）。"""
    return {
        "ok": False,
        "code": code,
        "error": {"type": code, "message": message, "details": details or {}},
    }


def _round(value: float | None, ndigits: int = 3) -> float | None:
    if value is None:
        return None
    return round(float(value), ndigits)
