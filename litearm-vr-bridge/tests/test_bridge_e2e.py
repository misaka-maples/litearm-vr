"""端到端：假 teleop + 假跟随服务 + 假头显 + 假上位机。

覆盖 DESIGN 的验收点：
  * M1：头显帧原样、逐帧、按序到 teleop；快照字段可用（帧率 / 延迟 / 转发耗时）
  * M2：teleop.stop 先停转发再 latch；无帧 500ms 自动 hold 且幂等；恢复不自动跟随
  * 4.1/4.2：快照契约字段齐备；动作回执进 events；/healthz 可访问
"""

from __future__ import annotations

import asyncio
import contextlib
import json
import sys
import tempfile
import unittest
import urllib.request
from pathlib import Path
from typing import Any, AsyncIterator, Callable

import websockets
from websockets.asyncio.client import connect
from websockets.asyncio.server import serve

from litearm_vr_bridge.bridge import Bridge
from litearm_vr_bridge.config import Config, KIND_FOLLOW_STM32, ProcessSpec
from litearm_vr_bridge.protocol import frame_topic, rpc_topic, status_topic

sys.path.insert(0, str(Path(__file__).resolve().parent))
from helpers import (  # noqa: E402
    FakeFollowServer,
    StatusWatcher,
    FakeTeleop,
    frame,
    free_port,
    zenoh_endpoint,
)


class _Stack:
    def __init__(
        self,
        bridge: Bridge,
        follow: FakeFollowServer,
        teleop: FakeTeleop,
        status: StatusWatcher,
        tmp: tempfile.TemporaryDirectory[str],
    ) -> None:
        self.bridge = bridge
        self.follow = follow
        self.teleop = teleop
        self.status = status
        self.tmp = tmp

    @property
    def teleop_frames(self) -> list[str]:
        return self.teleop.frames

    @property
    def port(self) -> int:
        return self.bridge.cfg.bridge_port

    def headset_url(self) -> str:
        return f"ws://127.0.0.1:{self.port}/"


async def build_stack(**overrides: Any) -> _Stack:
    """起假对端 + 桥（未 start；调用方决定生命周期）。"""
    follow = FakeFollowServer()
    await follow.start()
    tmp = tempfile.TemporaryDirectory()

    # 桥在 listen 端点上等对端连进来（与现场同形）；假 teleop 用 client 连上去
    zenoh_endpoint_ = zenoh_endpoint(free_port())
    teleop = FakeTeleop(zenoh_endpoint_, frame_topic("armA"))
    status = StatusWatcher(zenoh_endpoint_, status_topic("armA"), rpc_topic("armA"))

    params: dict[str, Any] = dict(
        bridge_host="127.0.0.1",
        bridge_port=free_port(),
        zenoh_listen_endpoints=(zenoh_endpoint_,),
        follow_host="127.0.0.1",
        follow_port=follow.port,
        status_hz=50.0,
        ping_hz=20.0,
        frame_warn_ms=100.0,
        frame_fallback_ms=250.0,
        event_ttl_ms=10_000.0,
        processes={},
        process_log_dir=Path(tmp.name),
    )
    params.update(overrides)
    cfg = Config(**params)
    return _Stack(Bridge(cfg), follow, teleop, status, tmp)


async def teardown_stack(stack: _Stack) -> None:
    await stack.bridge.close()
    await stack.teleop.stop()
    await stack.status.stop()
    await stack.follow.stop()
    stack.tmp.cleanup()


@contextlib.asynccontextmanager
async def running_bridge(
    *, wait_teleop: bool = True, **overrides: Any
) -> AsyncIterator[_Stack]:
    stack = await build_stack(**overrides)
    bridge = stack.bridge
    await bridge.start()
    await stack.status.start()   # 上位机订阅：快照从这一刻起才会进队列
    if wait_teleop:
        # 假 teleop 是 client，连桥的 listen 端点 —— 所以要等桥的会话先开起来
        await stack.teleop.start()
        await wait_for(lambda: bridge.forwarder.subscribed, timeout=5.0)
    try:
        yield stack
    finally:
        await teardown_stack(stack)


async def wait_for(predicate: Callable[[], bool], timeout: float = 3.0) -> None:
    loop = asyncio.get_running_loop()
    deadline = loop.time() + timeout
    while loop.time() < deadline:
        if predicate():
            return
        await asyncio.sleep(0.02)
    raise AssertionError("等待条件超时")


async def read_snapshot(ws: Any, predicate: Callable[[dict], bool], timeout: float = 3.0) -> dict:
    loop = asyncio.get_running_loop()
    deadline = loop.time() + timeout
    latest: dict | None = None
    while loop.time() < deadline:
        remaining = max(deadline - loop.time(), 0.01)
        raw = await ws.recv(remaining)
        if raw is None:
            break
        latest = json.loads(raw)
        if predicate(latest):
            return latest
    raise AssertionError(f"快照条件超时，最后一份：{json.dumps(latest, ensure_ascii=False)[:400]}")


class SnapshotContractTest(unittest.IsolatedAsyncioTestCase):
    async def test_snapshot_matches_studio_contract(self) -> None:
        async with running_bridge() as stack:
            status = stack.status
            async with connect(stack.headset_url()) as headset:
                first = json.loads(await status.recv(2.0))
                self.assertTrue(first["bridge"]["online"])
                self.assertFalse(first["headset"]["online"])
                self.assertIsNone(first["headset"]["last_frame_age_ms"])

                for _ in range(5):
                    await headset.send(frame(True))

                snap = await read_snapshot(status, lambda s: s["headset"]["frames"] >= 5)

                # DESIGN 4.1 的字段一个都不能少
                self.assertIsInstance(snap["ts"], int)
                bridge = snap["bridge"]
                self.assertIsInstance(bridge["forward_cost_ms"], (int, float))
                self.assertGreaterEqual(bridge["forward_cost_ms"], 0.0)
                self.assertLess(bridge["forward_cost_ms"], 50.0)

                # zenoh 那一段也要在快照里：上位机看不到自己的订阅对端，
                # 得靠桥告诉它"我这边是什么情况"。漏掉过一次，所以锁住。
                zenoh = snap["zenoh"]
                self.assertTrue(zenoh["ready"])
                self.assertEqual(zenoh["arm_id"], "armA")
                self.assertEqual(zenoh["frame_topic"], "litearm/v4/armA/vr_frame")
                self.assertIn("subscribed", zenoh["studio"])

                head = snap["headset"]
                self.assertTrue(head["online"])
                self.assertGreater(head["fps"], 0.0)
                self.assertGreaterEqual(head["latency_ms"], 0.0)
                self.assertLess(head["latency_ms"], 1000.0)
                self.assertIsInstance(head["last_frame_age_ms"], (int, float))
                self.assertTrue(head["following"])
                self.assertEqual(head["frames"], 5)

                arm = snap["arm"]
                self.assertEqual(arm["source"], "follow_server")
                self.assertEqual(len(arm["q"]), 7)
                self.assertIn(arm["state"], ("holding", "following"))
                self.assertEqual(arm["fault"], [])

                self.assertEqual(
                    set(snap["processes"]),
                    {"teleop", "follow_server", "status_aggregator"},
                )
                self.assertEqual(snap["processes"]["teleop"], "unknown")
                self.assertEqual(snap["owner"], "vr")
                self.assertFalse(snap["fallback"]["active"])
                self.assertIsNone(snap["fallback"]["reason"])
                self.assertIsInstance(snap["events"], list)
                self.assertEqual(snap["link"]["state"], "following")

    async def test_healthz_served_over_http(self) -> None:
        async with running_bridge() as stack:
            def fetch() -> dict:
                with urllib.request.urlopen(
                    f"http://127.0.0.1:{stack.port}/healthz", timeout=2
                ) as resp:
                    return json.loads(resp.read().decode())

            payload = await asyncio.to_thread(fetch)
            self.assertTrue(payload["ok"])
            self.assertFalse(payload["headset_online"])
            self.assertIn("state", payload)

    async def test_preflight_health_probe_recognizes_the_running_bridge(self) -> None:
        """预检用裸 socket 问 `/healthz`；它必须能读懂真桥的应答。

        桥的 `/healthz` 走 websockets 的 `process_request`，只认 HTTP/1.1 ——
        预检探针写成 1.0 时对真桥一条响应都收不到，`port_bridge`/`zenoh_port`
        就把"本服务已在运行"误报成"被别的程序占用"。
        """
        from litearm_vr_bridge.preflight import _health_json, _looks_like_bridge

        async with running_bridge() as stack:
            payload = await asyncio.to_thread(
                _health_json, "127.0.0.1", stack.port
            )
            self.assertTrue(_looks_like_bridge(payload))


class ForwardingTest(unittest.IsolatedAsyncioTestCase):
    async def test_latest_pose_and_grip_edges_arrive_byte_identical_in_order(self) -> None:
        async with running_bridge() as stack:
            sent = [frame((i // 5) % 2 == 0, ts_ms=1_787_641_468_000 + i * 100) for i in range(20)]
            status = stack.status
            async with connect(stack.headset_url()) as headset:
                for item in sent:
                    await headset.send(item)
                await wait_for(lambda: sent[-1] in stack.teleop_frames)
                indices = [sent.index(raw) for raw in stack.teleop_frames]
                self.assertEqual(indices, sorted(set(indices)))
                # First pose of every grip edge and latest pose must survive.
                for index in (0, 5, 10, 15, 19):
                    self.assertIn(index, indices)
                snap = await read_snapshot(status, lambda s:
                    s["headset"]["frames_forwarded"] + s["headset"]["frames_dropped"] >= len(sent))
                self.assertEqual(snap["headset"]["frames_forwarded"] +
                                 snap["headset"]["frames_dropped"], len(sent))
                self.assertEqual(snap["headset"]["bad_frames"], 0)

    async def test_bad_frame_still_forwarded(self) -> None:
        # DESIGN 6.1：不改帧内容 —— 坏帧也原样转发（只是统计里记一笔）
        async with running_bridge() as stack:
            status = stack.status
            async with connect(stack.headset_url()) as headset:
                await headset.send("{not json")
                await wait_for(lambda: len(stack.teleop_frames) == 1)
                self.assertEqual(stack.teleop_frames[0], "{not json")
                snap = await read_snapshot(status, lambda s: s["headset"]["frames"] >= 1)
                self.assertEqual(snap["headset"]["bad_frames"], 1)
                self.assertFalse(snap["headset"]["following"])

    async def test_frames_dropped_while_teleop_down(self) -> None:
        async with running_bridge(wait_teleop=False) as stack:
            status = stack.status
            async with connect(stack.headset_url()) as headset:
                for _ in range(3):
                    await headset.send(frame(True))
                snap = await read_snapshot(status, lambda s: s["headset"]["frames"] >= 3)
                self.assertFalse(snap["bridge"]["teleop_connected"])
                self.assertEqual(snap["headset"]["frames_dropped"], 3)
                self.assertTrue(snap["headset"]["online"])  # 头显照常在推


class TeleopActionTest(unittest.IsolatedAsyncioTestCase):
    async def test_teleop_stop_blocks_frames_then_latches(self) -> None:
        async with running_bridge() as stack:
            status = stack.status
            async with connect(stack.headset_url()) as headset:
                for _ in range(3):
                    await headset.send(frame(True))
                # 等三帧（去抖 3 帧）真的被处理：这之后才谈得上"已跟随 → 停遥操"
                following = await read_snapshot(status, lambda s: s["headset"]["following"])
                self.assertEqual(following["link"]["state"], "following")
                await status.call({"action": "teleop.stop"})

                await wait_for(lambda: stack.follow.count("latch") >= 1)
                forwarded_at_stop = len(stack.teleop_frames)
                blocked_snap = await read_snapshot(
                    status, lambda s: s["link"]["forward_enabled"] is False
                )
                self.assertFalse(blocked_snap["link"]["forward_enabled"])
                self.assertFalse(blocked_snap["link"]["enabled"])
                self.assertEqual(blocked_snap["link"]["state"], "latched")

                # 停掉之后头显还在推，但一个字都不许再进 teleop（先不问、后持位的顺序）
                for _ in range(5):
                    await headset.send(frame(True))
                await asyncio.sleep(0.3)
                self.assertEqual(len(stack.teleop_frames), forwarded_at_stop)

                snap = await read_snapshot(status, lambda s: s["headset"]["frames"] >= 8)
                self.assertEqual(snap["headset"]["frames_blocked"], 5)
                self.assertIn("teleop_stopped", [e["code"] for e in snap["events"]])
                self.assertIn("latch_done", [e["code"] for e in snap["events"]])

    async def test_teleop_start_reenables_and_sends_start(self) -> None:
        async with running_bridge() as stack:
            status = stack.status
            async with connect(stack.headset_url()) as headset:
                await headset.send(frame(True))          # 头显先接上
                await asyncio.sleep(0.1)
                await status.call({"action": "teleop.stop"})
                await wait_for(lambda: stack.follow.count("latch") >= 1)

                await status.call({"action": "teleop.start"})
                # 队列里可能还有动作之前推的陈旧快照，按"事件出现"来等最新一份
                snap = await read_snapshot(
                    status,
                    lambda s: "teleop_started" in [e["code"] for e in s["events"]],
                )
                self.assertTrue(snap["link"]["forward_enabled"])
                self.assertTrue(snap["link"]["enabled"])
                # 刚从 stop 出来：只打开转发，不替操作员 arming 跟随服务
                self.assertEqual(stack.follow.count("start"), 0)
                self.assertFalse(snap["headset"]["following"])
                self.assertIn(
                    "teleop_start_needs_regrip", [e["code"] for e in snap["events"]]
                )

                await headset.send(frame(True))
                await wait_for(lambda: len(stack.teleop_frames) >= 1)

    async def test_cold_teleop_start_arms_follow_server(self) -> None:
        async with running_bridge() as stack:
            status = stack.status
            await status.call({"action": "teleop.start"})
            await wait_for(lambda: stack.follow.count("start") >= 1)
            snap = await read_snapshot(
                status, lambda s: any(e["code"] == "start_done" for e in s["events"])
            )
            self.assertTrue(snap["link"]["forward_enabled"])

    async def test_teleop_start_reports_unwritable_process_log_dir(self) -> None:
        """进程起不来时 `teleop.start` 要失败并说出原因，不能只进 journal（issue #27）。

        现场形态：用户级安装把 `PROCESS_LOG_DIR` 指到不可写的 `/var/log/...`，
        supervisor 打不开日志文件就直接不 spawn，而旧回执照样 `ok: true` ——
        上位机只看到"点了没反应"。
        """
        with tempfile.NamedTemporaryFile() as not_a_dir:
            follow = ProcessSpec(name="follow_server", argv=("python3", "-c", "pass"))
            async with running_bridge(
                processes={"follow_server": follow},
                process_log_dir=Path(not_a_dir.name),
                wait_teleop=False,
            ) as stack:
                reply = await stack.status.call({"action": "teleop.start"})

                self.assertIsNotNone(reply)
                self.assertFalse(reply["ok"])
                self.assertEqual(reply["code"], "ProcessStartFailed")
                self.assertIn("follow_server", reply["error"]["message"])
                self.assertIn("日志文件打不开", reply["error"]["message"])

    async def test_estop_sends_stop_and_stops_forwarding(self) -> None:
        async with running_bridge() as stack:
            status = stack.status
            async with connect(stack.headset_url()) as headset:
                for _ in range(3):
                    await headset.send(frame(True))
                await wait_for(lambda: len(stack.teleop_frames) >= 1)

                await status.call({"action": "estop"})
                await wait_for(lambda: stack.follow.count("stop") >= 1)
                # 状态翻转是同步的，但 stop 的回执要等 TCP 往返，所以等事件而不是等状态
                snap = await read_snapshot(
                    status, lambda s: "stop_done" in [e["code"] for e in s["events"]]
                )
                self.assertFalse(snap["link"]["forward_enabled"])
                codes = [e["code"] for e in snap["events"]]
                self.assertIn("estop", codes)
                self.assertIn("stop_done", codes)

    async def test_unknown_action_reported(self) -> None:
        async with running_bridge() as stack:
            status = stack.status
            await status.call({"action": "no.such.action"})
            snap = await read_snapshot(
                status, lambda s: any(e["code"] == "unknown_action" for e in s["events"])
            )
            self.assertTrue(
                any("no.such.action" in e["message"] for e in snap["events"])
            )

    async def test_process_action_without_config_fails_cleanly(self) -> None:
        async with running_bridge() as stack:
            status = stack.status
            await status.call({"action": "process.start", "name": "teleop"})
            snap = await read_snapshot(
                status, lambda s: any(e["code"] == "process_start_failed" for e in s["events"])
            )
            event = next(e for e in snap["events"] if e["code"] == "process_start_failed")
            self.assertIn("未配置", event["message"])

    async def test_event_ack_clears(self) -> None:
        async with running_bridge() as stack:
            status = stack.status
            await status.call({"action": "ping"})
            await read_snapshot(
                status, lambda s: any(e["code"] == "pong" for e in s["events"])
            )
            await status.call({"action": "event.clear"})
            snap = await read_snapshot(
                status,
                lambda s: any(e["code"] == "events_cleared" for e in s["events"]),
            )
            self.assertEqual([e["code"] for e in snap["events"]], ["events_cleared"])


class FallbackTest(unittest.IsolatedAsyncioTestCase):
    async def test_no_frame_holds_once_then_needs_regrip(self) -> None:
        async with running_bridge() as stack:
            status = stack.status
            async with connect(stack.headset_url()) as headset:
                for _ in range(3):
                    await headset.send(frame(True))
                await wait_for(lambda: len(stack.teleop_frames) >= 1)
                following = await read_snapshot(status, lambda s: s["headset"]["following"])
                self.assertEqual(following["link"]["state"], "following")

                # 拔线：不再发帧
                snap = await read_snapshot(status, lambda s: s["fallback"]["active"], timeout=3.0)
                self.assertEqual(snap["link"]["state"], "fallback")
                self.assertFalse(snap["headset"]["following"])
                self.assertFalse(snap["headset"]["online"])
                self.assertEqual(stack.follow.count("hold"), 1)
                self.assertEqual(stack.follow.count("latch"), 0)
                codes = [e["code"] for e in snap["events"]]
                self.assertIn("frame_stall", codes)
                self.assertIn("fallback_hold", codes)

                # 幂等：再等一会儿也只有一次 hold
                await asyncio.sleep(0.5)
                self.assertEqual(stack.follow.count("hold"), 1)

                # 帧流恢复：不自动恢复跟随
                for _ in range(6):
                    await headset.send(frame(True))
                recovered = await read_snapshot(
                    status, lambda s: s["fallback"]["active"] is False and s["headset"]["online"]
                )
                self.assertFalse(recovered["headset"]["following"])
                self.assertEqual(recovered["link"]["state"], "latched")
                self.assertTrue(recovered["link"]["rearm_required"])

                # 松开再按 grip → 恢复跟随
                for _ in range(3):
                    await headset.send(frame(False))
                for _ in range(3):
                    await headset.send(frame(True))
                refollow = await read_snapshot(status, lambda s: s["headset"]["following"])
                self.assertEqual(refollow["link"]["state"], "following")

    async def test_warn_threshold_reports_stall_without_hold(self) -> None:
        async with running_bridge(frame_warn_ms=80.0, frame_fallback_ms=5000.0) as stack:
            status = stack.status
            async with connect(stack.headset_url()) as headset:
                await headset.send(frame(True))
                snap = await read_snapshot(
                    status, lambda s: any(e["code"] == "frame_stall" for e in s["events"])
                )
                self.assertFalse(snap["fallback"]["active"])
                self.assertEqual(stack.follow.count("hold"), 0)

    async def test_fallback_disabled_only_warns(self) -> None:
        async with running_bridge(fallback_enabled=False) as stack:
            status = stack.status
            async with connect(stack.headset_url()) as headset:
                await headset.send(frame(True))
                snap = await read_snapshot(
                    status,
                    lambda s: any(e["code"] == "fallback_disabled" for e in s["events"]),
                    timeout=3.0,
                )
                self.assertFalse(snap["fallback"]["active"])
                self.assertEqual(stack.follow.count("hold"), 0)

    async def test_hold_retried_when_follow_server_refuses(self) -> None:
        async with running_bridge() as stack:
            stack.follow.respond = False  # 跟随服务收下命令但不回包
            status = stack.status
            async with connect(stack.headset_url()) as headset:
                await headset.send(frame(True))
                await read_snapshot(status, lambda s: s["fallback"]["active"], timeout=3.0)
                # 首次失败后每 1s 重试；这里只验证"确实重试了"
                await wait_for(lambda: stack.follow.count("hold") >= 2, timeout=8.0)


class RecenterTest(unittest.IsolatedAsyncioTestCase):
    async def test_recenter_latches_and_needs_a_fresh_grip(self) -> None:
        async with running_bridge() as stack:
            status = stack.status
            async with connect(stack.headset_url()) as headset:
                for _ in range(3):
                    await headset.send(frame(True, recenter=0))
                following = await read_snapshot(
                    status, lambda s: s["headset"]["following"])
                self.assertEqual(following["headset"]["recenter"], 0)
                self.assertFalse(following["headset"]["recenter_pending"])
                self.assertFalse(following["link"]["recenter_required"])

                # 手势要求双手松开：同一帧带新坐标系和 grip=false。
                await headset.send(frame(False, recenter=1))
                snap = await read_snapshot(
                    status, lambda s: s["link"]["recenter_required"])
                self.assertEqual(snap["headset"]["recenter"], 1)
                self.assertTrue(snap["headset"]["recenter_pending"])
                self.assertTrue(snap["link"]["rearm_required"])
                self.assertEqual(snap["link"]["recenter_count"], 1)
                self.assertFalse(snap["headset"]["following"])
                self.assertEqual(snap["link"]["state"], "latched")
                self.assertIn("recenter_received",
                              [e["code"] for e in snap["events"]])
                # 桥只报状态；hold 由 teleop 自己下发。
                self.assertEqual(stack.follow.count("hold"), 0)
                # 带新计数器的原始帧已原样转发给 teleop。
                self.assertTrue(any('"recenter":1' in f for f in stack.teleop_frames))

                # 同一计数器不再重复触发（重复事件的判据在 governor 单测里钉住；
                # 这里不再持续读状态队列，避免 50Hz 快照让循环永远读不到空）。
                for _ in range(3):
                    await headset.send(frame(False, recenter=1))
                    await asyncio.sleep(0.01)

                # 重新按 grip → 恢复跟随并清掉 recenter 待办。
                for _ in range(3):
                    await headset.send(frame(True, recenter=1))
                refollow = await read_snapshot(
                    status, lambda s: s["headset"]["following"])
                self.assertFalse(refollow["link"]["recenter_required"])
                self.assertFalse(refollow["headset"]["recenter_pending"])
                self.assertEqual(refollow["link"]["recenter_count"], 1)


class ConsoleActionTest(unittest.IsolatedAsyncioTestCase):
    """上位机 VR 页的五条动作：ports.list / arms.set / config.*。

    形状（请求、回执、`config.schema`）照 `litearm-studio` 的 `vrDaemonClient`
    与 `--fake` 的桥件；判据（忙、自定义命令、同名口）在**桥**这边一处。
    """

    async def test_ports_list_matches_console_shape(self) -> None:
        async with running_bridge() as stack:
            reply = await stack.status.call({"action": "ports.list"})
            self.assertIsNotNone(reply)
            assert reply is not None
            self.assertTrue(reply["ok"], reply)
            self.assertEqual(reply["code"], "ports_listed")
            result = reply["result"]
            self.assertIn(result["mode"], ("stm32", "sdk"))
            self.assertIsInstance(result["ports"], list)
            for item in result["ports"]:
                self.assertIsInstance(item["path"], str)
                self.assertIn(item["kind"], ("by-id", "serial", "can"))

    async def test_single_right_slot_arm_reports_side_right(self) -> None:
        """单臂正装占 right 槽时，快照必须报 `arm.side="right"`（issue #26）。

        上位机的负载卡和 3D 预览按这个字段选槽；缺席时它们会退回第一个空槽，
        把右槽的臂画到左臂下面。
        """
        async with running_bridge(arm_side="right") as stack:
            snap = await read_snapshot(stack.status, lambda s: True)
            self.assertEqual(snap["arm"]["side"], "right")

    async def test_arms_set_persists_and_updates_the_snapshot(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            manifest_path = Path(tmp) / "arms.json"
            async with running_bridge(manifest_path=manifest_path) as stack:
                before = await read_snapshot(stack.status, lambda s: True)
                self.assertEqual(before["arm"]["device"], "/dev/ttyACM0")
                self.assertEqual(before["arm"]["device_source"], "config")
                self.assertEqual(before["arm"]["side"], "left")

                reply = await stack.status.call(
                    {
                        "action": "arms.set",
                        "devices": {"armA": "/dev/ttyFAKE"},
                        "grippers": {"armA": "can9"},
                    }
                )
                assert reply is not None
                self.assertTrue(reply["ok"], reply)
                self.assertEqual(reply["result"]["applied"], ["armA"])
                self.assertEqual(
                    reply["result"]["arms"][0]["device"], "/dev/ttyFAKE"
                )
                self.assertTrue(manifest_path.is_file())

                snap = await read_snapshot(
                    stack.status, lambda s: s["arm"]["device"] == "/dev/ttyFAKE"
                )
                self.assertEqual(snap["arm"]["gripper"], "can9")
                self.assertEqual(snap["arm"]["device_source"], "record")
                self.assertIsNotNone(snap["arm"]["device_confirmed_at"])

                # 同样的保存再来一次：没有改动，不重写确认时间
                reply = await stack.status.call(
                    {
                        "action": "arms.set",
                        "devices": {"armA": "/dev/ttyFAKE"},
                        "grippers": {"armA": "can9"},
                    }
                )
                assert reply is not None
                self.assertTrue(reply["ok"])
                self.assertEqual(reply["result"]["applied"], [])

    async def test_arms_set_rejections_are_human_readable(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            async with running_bridge(
                manifest_path=Path(tmp) / "arms.json"
            ) as stack:
                for payload, needle in (
                    ({"action": "arms.set"}, "devices"),
                    ({"action": "arms.set", "devices": {"armB": "/dev/x"}}, "armB"),
                    ({"action": "arms.set", "devices": {"armA": "  "}}, "空值"),
                ):
                    reply = await stack.status.call(payload)
                    assert reply is not None
                    self.assertFalse(reply["ok"], reply)
                    self.assertEqual(reply["code"], "BadRequest")
                    self.assertIn(needle, reply["error"]["message"])

    async def test_arms_set_refuses_custom_follow_command(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            async with running_bridge(
                manifest_path=Path(tmp) / "arms.json",
                processes={
                    "follow_server": ProcessSpec(
                        name="follow_server", argv=("my-follow", "--serial", "/dev/x")
                    )
                },
            ) as stack:
                reply = await stack.status.call(
                    {"action": "arms.set", "devices": {"armA": "/dev/ttyFAKE"}}
                )
                assert reply is not None
                self.assertFalse(reply["ok"], reply)
                self.assertEqual(reply["code"], "Unsupported")
                self.assertIn("自定义", reply["error"]["message"])

    async def test_arms_set_refuses_custom_aggregator_command(self) -> None:
        """自定义汇总命令里的口桥也改不了：必须拒绝，不能落一份界面自嗨的记录。"""
        with tempfile.TemporaryDirectory() as tmp:
            async with running_bridge(
                manifest_path=Path(tmp) / "arms.json",
                processes={
                    "status_aggregator": ProcessSpec(
                        name="status_aggregator",
                        argv=("my-aggregator", "--arm", "armA=/dev/x"),
                    )
                },
            ) as stack:
                reply = await stack.status.call(
                    {"action": "arms.set", "devices": {"armA": "/dev/ttyFAKE"}}
                )
                assert reply is not None
                self.assertFalse(reply["ok"], reply)
                self.assertEqual(reply["code"], "Unsupported")
                self.assertIn("STATUS_AGGREGATOR_CMD", reply["error"]["message"])

    async def test_arms_set_busy_while_follow_is_running(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            async with running_bridge(
                manifest_path=Path(tmp) / "arms.json",
                follow_serial="",
                processes={
                    "follow_server": ProcessSpec(
                        name="follow_server", argv=("sleep", "300"),
                        kind=KIND_FOLLOW_STM32,
                    )
                },
            ) as stack:
                started = await stack.status.call(
                    {"action": "process.start", "name": "follow_server"}
                )
                assert started is not None
                self.assertTrue(started["ok"], started)
                try:
                    reply = await stack.status.call(
                        {"action": "arms.set", "devices": {"armA": "/dev/ttyFAKE"}}
                    )
                    assert reply is not None
                    self.assertFalse(reply["ok"], reply)
                    self.assertEqual(reply["code"], "Busy")
                    self.assertIn("follow_server", reply["error"]["message"])
                finally:
                    await stack.status.call(
                        {"action": "process.stop", "name": "follow_server"}
                    )

    async def test_config_schema_and_live_set(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            overrides = Path(tmp) / "overrides.json"
            async with running_bridge(overrides_path=overrides) as stack:
                reply = await stack.status.call({"action": "config.schema"})
                assert reply is not None
                self.assertTrue(reply["ok"], reply)
                result = reply["result"]
                self.assertEqual(result["overrides_file"], str(overrides))
                entries = {entry["path"]: entry for entry in result["entries"]}
                self.assertEqual(entries["bridge.log_level"]["value"], "INFO")
                self.assertEqual(entries["bridge.log_level"]["source"], "default")
                self.assertEqual(entries["bridge.log_level"]["apply"], "live")
                self.assertFalse(entries["bridge.host"]["writable"])
                self.assertTrue(entries["bridge.host"]["locked_why"])

                reply = await stack.status.call(
                    {"action": "config.set", "config": {"bridge": {"log_level": "DEBUG"}}}
                )
                assert reply is not None
                self.assertTrue(reply["ok"], reply)
                self.assertEqual(reply["result"]["applied"], ["bridge.log_level"])
                self.assertEqual(stack.bridge.cfg.log_level, "DEBUG")

                reply = await stack.status.call({"action": "config.schema"})
                assert reply is not None
                entries = {entry["path"]: entry for entry in reply["result"]["entries"]}
                self.assertEqual(entries["bridge.log_level"]["value"], "DEBUG")
                self.assertEqual(entries["bridge.log_level"]["source"], "override")

                reply = await stack.status.call(
                    {"action": "config.reset", "paths": ["bridge.log_level"]}
                )
                assert reply is not None
                self.assertTrue(reply["ok"], reply)
                self.assertEqual(reply["result"]["applied"], ["bridge.log_level"])
                self.assertEqual(stack.bridge.cfg.log_level, "INFO")

    async def test_config_restart_key_is_stored_but_not_applied(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            overrides = Path(tmp) / "overrides.json"
            async with running_bridge(
                overrides_path=overrides, frame_warn_ms=100.0
            ) as stack:
                reply = await stack.status.call(
                    {"action": "config.set",
                     "config": {"safety": {"frame_warn_ms": 120}}}
                )
                assert reply is not None
                self.assertTrue(reply["ok"], reply)
                self.assertEqual(reply["result"]["applied"], [])
                self.assertIn("safety.frame_warn_ms", reply["result"]["pending_restart"])
                # 存了但**还没生效**：运行中的值保持旧值
                self.assertEqual(stack.bridge.cfg.frame_warn_ms, 100.0)
                entry = next(
                    item for item in reply["result"]["config"]
                    if item["path"] == "safety.frame_warn_ms"
                )
                self.assertEqual(entry["value"], 100.0)
                self.assertTrue(entry["pending_restart"])
                snap = await read_snapshot(stack.status, lambda s: True)
                self.assertEqual(snap["link"]["warn_ms"], 100.0)

                reply = await stack.status.call(
                    {"action": "config.reset", "paths": ["safety.frame_warn_ms"]}
                )
                assert reply is not None
                self.assertTrue(reply["ok"], reply)
                self.assertEqual(reply["result"]["applied"], [])
                self.assertEqual(reply["result"]["pending_restart"], [])

    async def test_config_set_persists_only_changed_paths(self) -> None:
        """补丁里没改的值不写进覆盖层，否则会把环境变量永久压住。"""
        with tempfile.TemporaryDirectory() as tmp:
            overrides = Path(tmp) / "overrides.json"
            async with running_bridge(overrides_path=overrides) as stack:
                reply = await stack.status.call(
                    {"action": "config.set",
                     "config": {"bridge": {"log_level": "INFO"},
                                "safety": {"frame_warn_ms": 120}}}
                )
                assert reply is not None
                self.assertTrue(reply["ok"], reply)
                self.assertEqual(reply["result"]["changed"], ["safety.frame_warn_ms"])
                payload = json.loads(overrides.read_text(encoding="utf-8"))
                self.assertEqual(payload, {"safety.frame_warn_ms": 120})

    async def test_config_set_back_to_active_cancels_a_pending_override(self) -> None:
        """把重启档改回运行中的值 = 撤掉旧覆盖，别让它在下次重启时突然生效。"""
        with tempfile.TemporaryDirectory() as tmp:
            overrides = Path(tmp) / "overrides.json"
            async with running_bridge(
                overrides_path=overrides, frame_warn_ms=200.0
            ) as stack:
                reply = await stack.status.call(
                    {"action": "config.set",
                     "config": {"safety": {"frame_warn_ms": 120}}}
                )
                assert reply is not None
                self.assertTrue(reply["ok"], reply)
                self.assertIn(
                    "safety.frame_warn_ms", reply["result"]["pending_restart"]
                )

                reply = await stack.status.call(
                    {"action": "config.set",
                     "config": {"safety": {"frame_warn_ms": 200}}}
                )
                assert reply is not None
                self.assertTrue(reply["ok"], reply)
                self.assertEqual(reply["result"]["pending_restart"], [])
                self.assertEqual(
                    json.loads(overrides.read_text(encoding="utf-8")), {}
                )

    async def test_config_set_same_value_keeps_an_applied_restart_override(self) -> None:
        """已生效的覆盖再存同值：不能删，否则重启后回退到 EnvironmentFile。"""
        with tempfile.TemporaryDirectory() as tmp:
            overrides = Path(tmp) / "overrides.json"
            overrides.write_text(
                json.dumps({"safety.frame_warn_ms": 120}) + "\n", encoding="utf-8"
            )
            cfg = Config.from_env({
                "FRAME_WARN_MS": "200",
                "BRIDGE_OVERRIDES_FILE": str(overrides),
                "BRIDGE_MANIFEST_FILE": str(Path(tmp) / "arms.json"),
                "TELEOP_CMD": "",
                "FOLLOW_SERVER_CMD": "",
                "STATUS_AGGREGATOR_CMD": "",
            })
            bridge = Bridge(cfg)
            self.assertEqual(bridge.cfg.frame_warn_ms, 120.0)

            reply = await bridge.handle_action(
                {"action": "config.set",
                 "config": {"safety": {"frame_warn_ms": 120}}}
            )
            self.assertTrue(reply["ok"], reply)
            self.assertEqual(reply["result"]["applied"], [])
            self.assertEqual(reply["result"]["pending_restart"], [])
            self.assertEqual(
                json.loads(overrides.read_text(encoding="utf-8")),
                {"safety.frame_warn_ms": 120},
            )

    async def test_config_set_same_value_keeps_an_applied_live_override(self) -> None:
        """live 档同理：保存同值不能当场把 DEBUG 掉回环境变量的 INFO。"""
        with tempfile.TemporaryDirectory() as tmp:
            overrides = Path(tmp) / "overrides.json"
            overrides.write_text(
                json.dumps({"bridge.log_level": "DEBUG"}) + "\n", encoding="utf-8"
            )
            cfg = Config.from_env({
                "LOG_LEVEL": "INFO",
                "BRIDGE_OVERRIDES_FILE": str(overrides),
                "BRIDGE_MANIFEST_FILE": str(Path(tmp) / "arms.json"),
                "TELEOP_CMD": "",
                "FOLLOW_SERVER_CMD": "",
                "STATUS_AGGREGATOR_CMD": "",
            })
            bridge = Bridge(cfg)
            self.assertEqual(bridge.cfg.log_level, "DEBUG")

            reply = await bridge.handle_action(
                {"action": "config.set",
                 "config": {"bridge": {"log_level": "DEBUG"}}}
            )
            self.assertTrue(reply["ok"], reply)
            self.assertEqual(reply["result"]["applied"], [])
            self.assertEqual(bridge.cfg.log_level, "DEBUG")
            self.assertEqual(
                json.loads(overrides.read_text(encoding="utf-8")),
                {"bridge.log_level": "DEBUG"},
            )

    async def test_config_rejections(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            async with running_bridge(
                overrides_path=Path(tmp) / "overrides.json"
            ) as stack:
                cases = (
                    ({"action": "config.set"}, "config"),
                    ({"action": "config.set", "config": {}}, "config"),
                    ({"action": "config.set",
                      "config": {"nope": {"x": 1}}}, "不认识的配置项"),
                    ({"action": "config.set",
                      "config": {"bridge": {"host": "1.2.3.4"}}}, "不从页面上改"),
                    ({"action": "config.set",
                      "config": {"bridge": {"log_level": "TRACE"}}}, "只认"),
                    ({"action": "config.reset", "paths": ["nope.key"]}, "不认识的配置项"),
                    ({"action": "config.reset", "paths": []}, "paths"),
                )
                for payload, needle in cases:
                    reply = await stack.status.call(payload)
                    assert reply is not None
                    self.assertFalse(reply["ok"], reply)
                    self.assertEqual(reply["code"], "BadRequest")
                    self.assertIn(needle, reply["error"]["message"])


class ShutdownTest(unittest.IsolatedAsyncioTestCase):
    async def test_shutdown_latches_then_exits_with_live_clients(self) -> None:
        """systemd 重启的场景：客户端还连着、正在跟随时，close() 必须先 latch 再干净退出。"""
        stack = await build_stack()
        bridge = stack.bridge
        await bridge.start()
        await stack.status.start()
        await stack.teleop.start()
        await wait_for(lambda: bridge.forwarder.subscribed, timeout=5.0)
        try:
            status = stack.status
            async with connect(stack.headset_url()) as headset:
                for _ in range(3):
                    await headset.send(frame(True))
                await read_snapshot(status, lambda s: s["headset"]["following"])

                await asyncio.wait_for(bridge.close(), timeout=10.0)

                self.assertGreaterEqual(stack.follow.count("latch"), 1)
                self.assertFalse(bridge.headset.headset_connected)
                self.assertEqual(bridge.hub.clients, 0)
                # 关掉之后发布者已 undeclare，匹配状态回到 false
                self.assertFalse(bridge.forwarder.subscribed)
                # 客户端应收到服务端关闭（1001 going away），而不是被静默丢弃
                # 桥关了以后不再有新快照 —— 收不到就是收不到（pub/sub 没有关闭帧）
                self.assertIsNone(await status.recv(1.0))
        finally:
            await teardown_stack(stack)

    async def test_close_is_idempotent(self) -> None:
        stack = await build_stack()
        await stack.bridge.start()
        try:
            await stack.bridge.close()
            await asyncio.wait_for(stack.bridge.close(), timeout=5.0)
        finally:
            await teardown_stack(stack)


class EffectorLifecycleTest(unittest.IsolatedAsyncioTestCase):
    async def test_independent_effector_stop_start_keeps_teleop_running(self) -> None:
        teleop_spec = ProcessSpec(name="teleop", argv=("sleep", "300"))
        eff_spec = ProcessSpec(name="effector", argv=("sleep", "300"))
        async with running_bridge(
            processes={"teleop": teleop_spec, "effector": eff_spec},
            effector_kind="gripper",
            effector_explicit=True,
            effector_remote="127.0.0.1:9003",
            wait_teleop=False,
        ) as stack:
            r1 = await stack.status.call({"action": "process.start", "name": "teleop"})
            r2 = await stack.status.call({"action": "process.start", "name": "effector"})
            assert r1 is not None and r2 is not None
            self.assertTrue(r1["ok"], r1)
            self.assertTrue(r2["ok"], r2)
            try:
                snap_up = await read_snapshot(
                    stack.status,
                    lambda s: s["processes"].get("teleop") == "running"
                    and s["processes"].get("effector") == "running",
                )
                self.assertEqual(snap_up["effector"]["kind"], "gripper")
                self.assertTrue(snap_up["effector"]["managed"])
                self.assertEqual(snap_up["effector"]["status"], "running")

                stop_eff = await stack.status.call({"action": "process.stop", "name": "effector"})
                assert stop_eff is not None
                self.assertTrue(stop_eff["ok"], stop_eff)
                snap_down = await read_snapshot(
                    stack.status,
                    lambda s: s["processes"].get("effector") == "stopped",
                )
                self.assertEqual(snap_down["processes"]["teleop"], "running")
            finally:
                await stack.status.call({"action": "process.stop", "name": "effector"})
                await stack.status.call({"action": "process.stop", "name": "teleop"})

    async def test_teleop_start_switches_effector_dynamically_with_record(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            rec_dir = root / "recs"
            fake_teleop = root / "fake_teleop.py"
            fake_eff = root / "fake_eff.py"
            fake_rec = root / "fake_rec.py"
            for script in (fake_teleop, fake_eff):
                script.write_text("import time\ntime.sleep(300)\n", encoding="utf-8")
            fake_rec.write_text(
                "import os, time\n"
                "from pathlib import Path\n"
                "p = Path(os.environ['LITEARM_RECORD_OUT'])\n"
                "p.parent.mkdir(parents=True, exist_ok=True)\n"
                "p.write_text('{}\\n', encoding='utf-8')\n"
                "time.sleep(300)\n",
                encoding="utf-8",
            )
            (root / "submodules/litearm-vr-teleop/teleop/launch").mkdir(parents=True)
            (root / "submodules/litearm-vr-teleop/teleop/scripts").mkdir(parents=True)
            (root / "submodules/litearm-vr-follow").mkdir(parents=True)
            cfg = Config.from_env({
                "BRIDGE_HOST": "127.0.0.1",
                "BRIDGE_PORT": str(free_port()),
                "BRIDGE_ROOT": str(root),
                "ZENOH_LISTEN_ENDPOINTS": zenoh_endpoint(free_port()),
                "FOLLOW_SERVER_CMD": "",
                "STATUS_AGGREGATOR_CMD": "",
                "TELEOP_LAUNCH_PY": sys.executable,
                "EFFECTOR_PYTHON": sys.executable,
                "TELEMETRY_RECORDER_CMD": f"{sys.executable} {fake_rec}",
                "EFFECTOR_KIND": "gripper",
                "TELEOP_GRIPPER_REMOTE": "127.0.0.1:9003",
                "PROCESS_LOG_DIR": str(root / "logs"),
            })
            # Replace real upstream script paths with sleep stubs while keeping real config wiring.
            (root / "submodules/litearm-vr-teleop/teleop/launch/run_teleop_webxr.py").write_text(
                "import time\ntime.sleep(300)\n", encoding="utf-8"
            )
            (root / "submodules/litearm-vr-teleop/teleop/scripts/effector_node.py").write_text(
                "import time\ntime.sleep(300)\n", encoding="utf-8"
            )
            bridge = Bridge(cfg)
            await bridge.start()
            try:
                # 1) Start with gripper + record=True
                rep = await bridge.handle_action({
                    "action": "teleop.start",
                    "effector": "gripper",
                    "record": True,
                    "record_dir": str(rec_dir),
                })
                self.assertTrue(rep["ok"], rep)
                self.assertEqual(bridge.cfg.effector_kind, "gripper")
                self.assertIn("effector", bridge.cfg.processes)
                self.assertIn("--gripper", bridge.cfg.processes["teleop"].argv)
                self.assertIn("--no-spawn-effector", bridge.cfg.processes["teleop"].argv)
                self.assertTrue(bridge.supervisor.running("effector"))
                self.assertTrue(bridge.supervisor.running("teleop"))
                self.assertTrue(bridge.supervisor.running("telemetry_recorder"))

                # 2) Switch to hand
                rep2 = await bridge.handle_action({
                    "action": "teleop.start",
                    "effector": "hand",
                    "tcp_offset": [0.0, 0.0, 0.12],
                })
                self.assertTrue(rep2["ok"], rep2)
                self.assertEqual(bridge.cfg.effector_kind, "hand")
                self.assertIn("--hand", bridge.cfg.processes["teleop"].argv)
                self.assertIn("--tcp-offset", bridge.cfg.processes["teleop"].argv)
                self.assertTrue(bridge.supervisor.running("effector"))
                self.assertTrue(bridge.supervisor.running("teleop"))

                # 3) Switch to bare arm (none)
                rep3 = await bridge.handle_action({
                    "action": "teleop.start",
                    "effector": "none",
                })
                self.assertTrue(rep3["ok"], rep3)
                self.assertEqual(bridge.cfg.effector_kind, "none")
                self.assertNotIn("effector", bridge.cfg.processes)
                self.assertNotIn("effector", bridge.snapshot()["processes"])
                self.assertIn("--no-effector", bridge.cfg.processes["teleop"].argv)
                self.assertFalse(bridge.supervisor.running("effector"))
                self.assertTrue(bridge.supervisor.running("teleop"))
            finally:
                await bridge.close()


FAKE_GRIPPER_SERVER = """
import json, socket, sys, threading, time

port = int(sys.argv[1])
state_file = sys.argv[2]
initial_enabled = sys.argv[3] == "1"
open_enables = sys.argv[4] == "1"

state = {"enabled": initial_enabled, "opens": 0, "cmds": []}
lock = threading.Lock()

def flush_state():
    with lock:
        data = json.dumps(state)
    with open(state_file, "w", encoding="utf-8") as f:
        f.write(data)

flush_state()
srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
srv.bind(("127.0.0.1", port))
srv.listen(8)

def serve_conn(conn):
    with conn:
        buf = b""
        while True:
            chunk = conn.recv(4096)
            if not chunk:
                break
            buf += chunk
            while b"\\n" in buf:
                line, buf = buf.split(b"\\n", 1)
                if not line.strip():
                    continue
                msg = json.loads(line.decode("utf-8"))
                cmd = msg.get("cmd")
                with lock:
                    state["cmds"].append(cmd)
                    if cmd == "open":
                        state["opens"] += 1
                        if open_enables:
                            state["enabled"] = True
                    resp = {
                        "ok": True,
                        "cmd": cmd,
                        "enabled": state["enabled"],
                        "error_code": 1 if state["enabled"] else 0,
                        "fault_code": 0,
                        "fresh": True,
                        "can": "can0",
                    }
                flush_state()
                conn.sendall((json.dumps(resp) + "\\n").encode("utf-8"))

while True:
    conn, _ = srv.accept()
    threading.Thread(target=serve_conn, args=(conn,), daemon=True).start()
"""


class GripperServerSupervisionTest(unittest.IsolatedAsyncioTestCase):
    async def _run_fake_gripper_bridge(
        self,
        tmp: Path,
        *,
        initial_enabled: bool,
        open_enables: bool = True,
    ) -> tuple[Bridge, FakeFollowServer, int, Path]:
        follow = FakeFollowServer()
        await follow.start()
        grip_port = free_port()
        state_file = tmp / "grip_state.json"
        script = tmp / "fake_gripper.py"
        script.write_text(FAKE_GRIPPER_SERVER, encoding="utf-8")
        grip_spec = ProcessSpec(
            name="gripper_server",
            argv=(
                sys.executable,
                str(script),
                str(grip_port),
                str(state_file),
                "1" if initial_enabled else "0",
                "1" if open_enables else "0",
            ),
            kind="gripper-server",
        )
        manifest_path = tmp / "arms.json"
        cfg = Config(
            bridge_host="127.0.0.1",
            bridge_port=free_port(),
            zenoh_listen_endpoints=(zenoh_endpoint(free_port()),),
            follow_host="127.0.0.1",
            follow_port=follow.port,
            effector_kind="gripper",
            effector_explicit=True,
            effector_remote=f"127.0.0.1:{grip_port}",
            gripper_can="can0",
            gripper_endpoint=f"127.0.0.1:{grip_port}",
            processes={"gripper_server": grip_spec},
            process_log_dir=tmp / "logs",
            manifest_path=manifest_path,
        )
        bridge = Bridge(cfg)
        bridge._gripper_ready_timeout_s = 3.0
        bridge._gripper_settle_s = 0.2
        bridge._gripper_enable_timeout_s = 1.0
        await bridge.start()
        return bridge, follow, grip_port, state_file

    async def test_teleop_start_opens_limp_gripper_once_and_reports_snapshot(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            bridge, follow, _port, state_file = await self._run_fake_gripper_bridge(
                Path(td), initial_enabled=False, open_enables=True
            )
            try:
                rep = await bridge.handle_action({"action": "teleop.start"})
                self.assertTrue(rep["ok"], rep)
                snap = bridge.snapshot()
                self.assertTrue(snap["effector"]["gripper_managed"])
                self.assertEqual(snap["processes"]["gripper_server"], "running")
                self.assertIsNone(snap["processes_detail"]["gripper_server"]["last_error"])
                state = json.loads(state_file.read_text(encoding="utf-8"))
                self.assertTrue(state["enabled"])
                self.assertEqual(state["opens"], 1)
            finally:
                await bridge.close()
                await follow.stop()

    async def test_teleop_start_skips_open_when_already_enabled(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            bridge, follow, _port, state_file = await self._run_fake_gripper_bridge(
                Path(td), initial_enabled=True, open_enables=True
            )
            try:
                rep = await bridge.handle_action({"action": "teleop.start"})
                self.assertTrue(rep["ok"], rep)
                state = json.loads(state_file.read_text(encoding="utf-8"))
                self.assertTrue(state["enabled"])
                self.assertEqual(state["opens"], 0)
            finally:
                await bridge.close()
                await follow.stop()

    async def test_process_stop_restart_recheck_and_arms_set_busy(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            bridge, follow, _port, state_file = await self._run_fake_gripper_bridge(
                Path(td), initial_enabled=False, open_enables=False
            )
            try:
                # Start teleop: gripper stays limp -> non-critical warning, arm teleop still ok.
                rep = await bridge.handle_action({"action": "teleop.start"})
                self.assertTrue(rep["ok"], rep)
                snap = bridge.snapshot()
                self.assertEqual(snap["processes"]["gripper_server"], "running")
                self.assertIn(
                    "未使能",
                    snap["processes_detail"]["gripper_server"]["last_error"] or "",
                )
                self.assertTrue(
                    any(e["code"] == "gripper_start_warning" for e in snap["events"])
                )

                # Calling process.start while already running re-checks and returns clean error receipt.
                recheck = await bridge.handle_action(
                    {"action": "process.start", "processes": ["gripper_server"]}
                )
                self.assertFalse(recheck["ok"])
                self.assertEqual(recheck["code"], "ProcessFailed")
                self.assertIn("未使能", recheck["error"]["message"])

                # arms.set is rejected while gripper_server holds the CAN port.
                busy_rep = await bridge.handle_action(
                    {"action": "arms.set", "grippers": {"armA": "can1"}}
                )
                self.assertFalse(busy_rep["ok"])
                self.assertEqual(busy_rep["code"], "Busy")

                # process.stop stops gripper_server cleanly; arms.set then succeeds and updates --can.
                stop_rep = await bridge.handle_action(
                    {"action": "process.stop", "processes": ["gripper_server"]}
                )
                self.assertTrue(stop_rep["ok"], stop_rep)
                self.assertEqual(
                    bridge.snapshot()["processes"]["gripper_server"], "stopped"
                )
                set_rep = await bridge.handle_action(
                    {"action": "arms.set", "grippers": {"armA": "can1"}}
                )
                self.assertTrue(set_rep["ok"], set_rep)
                self.assertEqual(bridge.manifest.effector("armA").device, "can1")

                # Swap to a healthy script that enables on open, then restart via process.start.
                args = list(bridge.cfg.processes["gripper_server"].argv)
                self.assertEqual(args[5], "0")
                args[5] = "1"  # open_enables = "1"
                spec = ProcessSpec(
                    name="gripper_server", argv=tuple(args), kind="gripper-server"
                )
                bridge.cfg = Config(**{**bridge.cfg.__dict__, "processes": {"gripper_server": spec}})
                bridge.supervisor.respec({"gripper_server": spec})

                start_rep = await bridge.handle_action(
                    {"action": "process.start", "processes": ["gripper_server"]}
                )
                self.assertTrue(start_rep["ok"], start_rep)
                self.assertEqual(
                    bridge.snapshot()["processes"]["gripper_server"], "running"
                )
                self.assertIsNone(
                    bridge.snapshot()["processes_detail"]["gripper_server"]["last_error"]
                )
                self.assertTrue(json.loads(state_file.read_text(encoding="utf-8"))["enabled"])
            finally:
                await bridge.close()
                await follow.stop()

    async def test_crashed_gripper_server_surfaces_error_and_retries(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            tmp = Path(td)
            follow = FakeFollowServer()
            await follow.start()
            grip_port = free_port()
            script = tmp / "crash_then_ok.py"
            script.write_text(
                "import sys\nprint('CAN init boom', file=sys.stderr, flush=True)\nsys.exit(2)\n",
                encoding="utf-8",
            )
            grip_spec = ProcessSpec(
                name="gripper_server",
                argv=(sys.executable, str(script), str(grip_port)),
                kind="gripper-server",
            )
            cfg = Config(
                bridge_host="127.0.0.1",
                bridge_port=free_port(),
                zenoh_listen_endpoints=(zenoh_endpoint(free_port()),),
                follow_host="127.0.0.1",
                follow_port=follow.port,
                effector_kind="gripper",
                effector_explicit=True,
                effector_remote=f"127.0.0.1:{grip_port}",
                gripper_can="can0",
                gripper_endpoint=f"127.0.0.1:{grip_port}",
                processes={"gripper_server": grip_spec},
                process_log_dir=tmp / "logs",
            )
            bridge = Bridge(cfg)
            bridge._gripper_ready_timeout_s = 2.0
            bridge._gripper_settle_s = 0.1
            bridge._gripper_enable_timeout_s = 0.5
            await bridge.start()
            try:
                rep = await bridge.handle_action({"action": "teleop.start"})
                self.assertTrue(rep["ok"], rep)
                snap = bridge.snapshot()
                self.assertEqual(snap["processes"]["gripper_server"], "crashed")
                self.assertIn(
                    "CAN init boom",
                    snap["processes_detail"]["gripper_server"]["last_error"] or "",
                )
                retry_fail = await bridge.handle_action(
                    {"action": "process.start", "processes": ["gripper_server"]}
                )
                self.assertFalse(retry_fail["ok"])
                self.assertEqual(retry_fail["code"], "ProcessFailed")
                self.assertIn("CAN init boom", retry_fail["error"]["message"])

                # Replace with healthy fake server -> retry succeeds.
                state_file = tmp / "ok_state.json"
                script.write_text(FAKE_GRIPPER_SERVER, encoding="utf-8")
                ok_spec = ProcessSpec(
                    name="gripper_server",
                    argv=(sys.executable, str(script), str(grip_port), str(state_file), "1", "1"),
                    kind="gripper-server",
                )
                bridge.supervisor.respec({"gripper_server": ok_spec})
                bridge.cfg = Config(**{**bridge.cfg.__dict__, "processes": {"gripper_server": ok_spec}})
                retry_ok = await bridge.handle_action(
                    {"action": "process.start", "processes": ["gripper_server"]}
                )
                self.assertTrue(retry_ok["ok"], retry_ok)
                self.assertEqual(
                    bridge.snapshot()["processes"]["gripper_server"], "running"
                )
            finally:
                await bridge.close()
                await follow.stop()

    async def test_unmanaged_modes_report_gripper_managed_false(self) -> None:
        for extra in (
            {"effector_kind": "none"},
            {"effector_kind": "hand", "effector_remote": "127.0.0.1:9004"},
            {"effector_kind": "gripper", "effector_remote": "192.168.31.9:9003"},
        ):
            with self.subTest(extra=extra):
                async with running_bridge(wait_teleop=False, **extra) as stack:
                    snap = stack.bridge.snapshot()
                    self.assertFalse(snap["effector"]["gripper_managed"])
                    self.assertNotIn("gripper_server", snap["processes"])


class RuntimeHomeAndTcpOffsetTest(unittest.IsolatedAsyncioTestCase):
    async def test_config_set_reset_updates_snapshot_overrides_and_teleop_argv(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            root = Path(td)
            cfg_dir = root / "submodules/litearm-vr-teleop/teleop/config"
            cfg_dir.mkdir(parents=True)
            (root / "submodules/litearm-vr-teleop/teleop/launch").mkdir(parents=True)
            (root / "submodules/litearm-vr-teleop/teleop/scripts").mkdir(parents=True)
            (cfg_dir / "teleop.yaml").write_text(
                "\n".join(
                    [
                        "sim:",
                        "  q_home: [-1.1, 0.2, 0.0, -1.5, 0.0, 0.0, 0.0]",
                        "  single_q_home: [0.1, -0.3, 0.0, -1.9, 0.0, 0.0, 0.0]",
                        "tuning:",
                        "  tcp_offset: [0.0, 0.0, 0.0]",
                        "effector:",
                        "  gripper_tcp_offset: [0.0, 0.0, 0.15]",
                        "",
                    ]
                ),
                encoding="utf-8",
            )
            overrides = root / "overrides.json"
            base_env = {
                "BRIDGE_ROOT": str(root),
                "EFFECTOR_KIND": "gripper",
                "FOLLOW_SERVER_CMD": "",
                "STATUS_AGGREGATOR_CMD": "",
                "GRIPPER_SERVER_CMD": "",
                "EFFECTOR_CMD": "",
            }
            cfg = Config.from_env(base_env, overrides_path=overrides)
            bridge = Bridge(cfg)

            snap0 = bridge.snapshot()
            self.assertEqual(snap0["effector"]["tcp_offset"], [0.0, 0.0, 0.15])
            self.assertEqual(snap0["effector"]["tcp_offset_source"], "yaml")
            self.assertEqual(snap0["effector"]["gripper_tcp_offset"], [0.0, 0.0, 0.15])
            self.assertIsNone(snap0["teleop"]["pending_mount"])
            self.assertEqual(snap0["teleop"]["home_key"], "q_home")
            self.assertEqual(snap0["teleop"]["home_setting"], "teleop.q_home")
            self.assertEqual(
                snap0["teleop"]["home_pose"], [-1.1, 0.2, 0.0, -1.5, 0.0, 0.0, 0.0]
            )
            self.assertEqual(snap0["teleop"]["home_pose_source"], "yaml")
            self.assertEqual(
                snap0["teleop"]["q_home"], [-1.1, 0.2, 0.0, -1.5, 0.0, 0.0, 0.0]
            )
            self.assertEqual(snap0["teleop"]["q_home_source"], "yaml")
            self.assertEqual(
                snap0["teleop"]["single_q_home"], [0.1, -0.3, 0.0, -1.9, 0.0, 0.0, 0.0]
            )
            self.assertEqual(snap0["teleop"]["single_q_home_source"], "yaml")

            new_home = [-1.2, 0.3, 0.0, -1.4, 0.0, 0.1, 0.0]
            rep = await bridge.handle_action(
                {
                    "action": "config.set",
                    "config": {
                        "effector": {"gripper_tcp_offset": [0.0, 0.0, 0.1627]},
                        "teleop": {"q_home": new_home},
                    },
                }
            )
            self.assertTrue(rep["ok"], rep)
            self.assertEqual(
                sorted(rep["result"]["applied"]),
                ["effector.gripper_tcp_offset", "teleop.q_home"],
            )
            self.assertEqual(rep["result"]["pending_restart"], [])

            snap1 = bridge.snapshot()
            self.assertEqual(snap1["effector"]["tcp_offset"], [0.0, 0.0, 0.1627])
            self.assertEqual(snap1["effector"]["tcp_offset_source"], "override")
            self.assertEqual(snap1["teleop"]["home_pose"], new_home)
            self.assertEqual(snap1["teleop"]["home_pose_source"], "override")
            self.assertEqual(snap1["teleop"]["q_home"], new_home)
            self.assertEqual(snap1["teleop"]["q_home_source"], "override")
            self.assertEqual(
                snap1["teleop"]["single_q_home"], [0.1, -0.3, 0.0, -1.9, 0.0, 0.0, 0.0]
            )
            self.assertEqual(snap1["teleop"]["single_q_home_source"], "yaml")

            argv = bridge.cfg.processes["teleop"].argv
            tcp_idx = argv.index("--tcp-offset")
            self.assertEqual(list(argv[tcp_idx + 1:tcp_idx + 4]), ["0", "0", "0.1627"])
            home_idx = argv.index("--q-home")
            self.assertEqual(
                list(argv[home_idx + 1:home_idx + 8]),
                ["-1.2", "0.3", "0", "-1.4", "0", "0.1", "0"],
            )
            self.assertNotIn("--single-q-home", argv)

            # Persistence across Config reload (and isolation when switching mount).
            reloaded = Config.from_env(base_env, overrides_path=overrides)
            self.assertEqual(
                reloaded.effective_tcp_offset(), ((0.0, 0.0, 0.1627), "override")
            )
            self.assertEqual(reloaded.effective_home_pose(), (tuple(new_home), "override"))
            reloaded_up = Config.from_env(
                {**base_env, "TELEOP_UPRIGHT": "1", "TELEOP_SIDE": "0"},
                overrides_path=overrides,
            )
            self.assertEqual(reloaded_up.teleop_mount, "single_upright")
            self.assertEqual(
                reloaded_up.effective_home_pose(),
                ((0.1, -0.3, 0.0, -1.9, 0.0, 0.0, 0.0), "yaml"),
            )
            self.assertNotIn("--q-home", reloaded_up.processes["teleop"].argv)
            self.assertNotIn("--single-q-home", reloaded_up.processes["teleop"].argv)

            # Editing inactive mount's home setting updates snapshot without touching active argv.
            up_home = [0.2, -0.4, 0.0, -1.8, 0.0, 0.1, 0.0]
            rep_up = await bridge.handle_action(
                {
                    "action": "config.set",
                    "config": {"teleop": {"single_q_home": up_home}},
                }
            )
            self.assertTrue(rep_up["ok"], rep_up)
            snap_inact = bridge.snapshot()
            self.assertEqual(snap_inact["teleop"]["home_pose"], new_home)
            self.assertEqual(snap_inact["teleop"]["single_q_home"], up_home)
            self.assertEqual(snap_inact["teleop"]["single_q_home_source"], "override")
            self.assertIn("--q-home", bridge.cfg.processes["teleop"].argv)
            self.assertNotIn("--single-q-home", bridge.cfg.processes["teleop"].argv)

            # Reset restores teleop.yaml defaults and drops CLI overrides.
            reset_rep = await bridge.handle_action(
                {
                    "action": "config.reset",
                    "paths": [
                        "effector.gripper_tcp_offset",
                        "teleop.q_home",
                        "teleop.single_q_home",
                    ],
                }
            )
            self.assertTrue(reset_rep["ok"], reset_rep)
            snap2 = bridge.snapshot()
            self.assertEqual(snap2["effector"]["tcp_offset"], [0.0, 0.0, 0.15])
            self.assertEqual(snap2["effector"]["tcp_offset_source"], "yaml")
            self.assertEqual(
                snap2["teleop"]["home_pose"], [-1.1, 0.2, 0.0, -1.5, 0.0, 0.0, 0.0]
            )
            self.assertEqual(snap2["teleop"]["home_pose_source"], "yaml")
            self.assertEqual(
                snap2["teleop"]["single_q_home"], [0.1, -0.3, 0.0, -1.9, 0.0, 0.0, 0.0]
            )
            self.assertEqual(snap2["teleop"]["single_q_home_source"], "yaml")
            self.assertNotIn("--tcp-offset", bridge.cfg.processes["teleop"].argv)
            self.assertNotIn("--q-home", bridge.cfg.processes["teleop"].argv)

    async def test_teleop_set_home_and_live_zenoh_rpc_hot_update(self) -> None:
        from litearm_vr_bridge.protocol import teleop_rpc_topic

        with tempfile.TemporaryDirectory() as td:
            overrides = Path(td) / "overrides.json"
            async with running_bridge(
                wait_teleop=True,
                overrides_path=overrides,
                effector_kind="gripper",
                effector_explicit=True,
            ) as stack:
                bridge = stack.bridge
                bridge._teleop_rpc_timeout_s = 1.0
                # Legacy/no-queryable teleop: persists override and warns via TeleopUpdateFailed.
                warn_home = [-1.0, 0.1, 0.0, -1.2, 0.0, 0.0, 0.0]
                no_rpc = await bridge.handle_action(
                    {"action": "teleop.set_home", "home_pose": warn_home}
                )
                self.assertFalse(no_rpc["ok"])
                self.assertEqual(no_rpc["code"], "TeleopUpdateFailed")
                self.assertTrue(overrides.is_file())
                self.assertEqual(bridge.snapshot()["teleop"]["home_pose"], warn_home)

                # Attach real Zenoh queryable on vr_teleop_rpc simulating teleop.
                live_state: dict[str, Any] = {
                    "mount": "single_side",
                    "home_key": "q_home",
                    "home": list(warn_home),
                    "q_min": [-2.8, -1.7, -2.8, -3.0, -2.8, -1.5, -1.5],
                    "q_max": [2.8, 1.7, 2.8, 0.03, 2.8, 1.5, 1.5],
                    "tcp": [0.0, 0.0, 0.0],
                    "busy": False,
                    "calls": [],
                }

                def _on_query(query: Any) -> None:
                    req = json.loads(bytes(query.payload).decode("utf-8"))
                    live_state["calls"].append(req)
                    act = req.get("action")
                    if act == "set_home":
                        pose = req["home_pose"]
                        if (
                            req.get("mount") is not None
                            and req["mount"] != live_state["mount"]
                        ):
                            resp = {
                                "ok": False,
                                "code": "MountMismatch",
                                "error": f"mount {req['mount']} != {live_state['mount']}",
                            }
                        elif (
                            req.get("home_key") is not None
                            and req["home_key"] != live_state["home_key"]
                        ):
                            resp = {
                                "ok": False,
                                "code": "MountMismatch",
                                "error": f"home_key {req['home_key']} != {live_state['home_key']}",
                            }
                        elif any(
                            val < lo or val > hi
                            for val, lo, hi in zip(
                                pose, live_state["q_min"], live_state["q_max"]
                            )
                        ):
                            resp = {
                                "ok": False,
                                "code": "OutOfRange",
                                "error": "home 位姿超出关节限位",
                            }
                        else:
                            live_state["home"] = list(pose)
                            resp = {
                                "ok": True,
                                "mount": live_state["mount"],
                                "home_key": live_state["home_key"],
                                "home_pose": live_state["home"],
                            }
                    elif act == "set_tcp_offset":
                        if live_state["busy"]:
                            resp = {"ok": False, "code": "Busy", "error": "gripping"}
                        else:
                            live_state["tcp"] = list(req["tcp_offset"])
                            resp = {"ok": True, "tcp_offset": live_state["tcp"]}
                    else:
                        resp = {"ok": False, "code": "UnknownAction", "error": str(act)}
                    query.reply(
                        query.key_expr,
                        json.dumps(resp, ensure_ascii=False).encode("utf-8"),
                    )

                queryable = stack.teleop._session.declare_queryable(
                    teleop_rpc_topic("armA"), _on_query
                )
                try:
                    # teleop.set_home hot-updates live teleop and persists.
                    home1 = [-0.9, 0.25, 0.0, -1.35, 0.0, 0.05, 0.0]
                    rep1 = await bridge.handle_action(
                        {
                            "action": "teleop.set_home",
                            "mount": "single_side",
                            "home_key": "q_home",
                            "home_pose": home1,
                        }
                    )
                    self.assertTrue(rep1["ok"], rep1)
                    self.assertTrue(rep1["result"]["teleop_updated"])
                    self.assertTrue(rep1["result"]["persisted"])
                    self.assertEqual(rep1["result"]["setting"], "teleop.q_home")
                    self.assertEqual(live_state["home"], home1)
                    self.assertEqual(bridge.snapshot()["teleop"]["home_pose"], home1)
                    self.assertEqual(live_state["calls"][-1]["mount"], "single_side")
                    self.assertEqual(live_state["calls"][-1]["home_key"], "q_home")

                    # Caller-side MountMismatch / BadRequest rejected without touching disk or teleop.
                    disk_before = overrides.read_text(encoding="utf-8")
                    bad_mount = await bridge.handle_action(
                        {
                            "action": "teleop.set_home",
                            "mount": "single_upright",
                            "home_pose": [0.2] * 7,
                        }
                    )
                    self.assertFalse(bad_mount["ok"])
                    self.assertEqual(bad_mount["code"], "MountMismatch")
                    self.assertEqual(live_state["home"], home1)
                    self.assertEqual(overrides.read_text(encoding="utf-8"), disk_before)

                    bad_key = await bridge.handle_action(
                        {
                            "action": "teleop.set_home",
                            "home_key": "single_q_home",
                            "home_pose": [0.2] * 7,
                        }
                    )
                    self.assertFalse(bad_key["ok"])
                    self.assertEqual(bad_key["code"], "MountMismatch")
                    self.assertEqual(live_state["home"], home1)
                    self.assertEqual(overrides.read_text(encoding="utf-8"), disk_before)

                    unknown_mount = await bridge.handle_action(
                        {
                            "action": "teleop.set_home",
                            "mount": "bogus",
                            "home_pose": [0.2] * 7,
                        }
                    )
                    self.assertFalse(unknown_mount["ok"])
                    self.assertEqual(unknown_mount["code"], "BadRequest")

                    # home.set alias with persist=False updates live without touching disk.
                    home2 = [-0.8, 0.3, 0.1, -1.2, 0.0, 0.1, 0.0]
                    rep2 = await bridge.handle_action(
                        {"action": "home.set", "home_pose": home2, "persist": False}
                    )
                    self.assertTrue(rep2["ok"], rep2)
                    self.assertFalse(rep2["result"]["persisted"])
                    self.assertTrue(rep2["result"]["teleop_updated"])
                    self.assertEqual(live_state["home"], home2)
                    self.assertEqual(overrides.read_text(encoding="utf-8"), disk_before)

                    # Invalid home_pose rejected.
                    bad = await bridge.handle_action(
                        {"action": "teleop.set_home", "home_pose": [1.0, 2.0]}
                    )
                    self.assertFalse(bad["ok"])
                    self.assertEqual(bad["code"], "BadRequest")

                    # Editing inactive mount setting via config.set must NOT call set_home RPC.
                    calls_before = len(live_state["calls"])
                    up_pose = [0.2, -0.4, 0.0, -1.8, 0.0, 0.1, 0.0]
                    inact_rep = await bridge.handle_action(
                        {
                            "action": "config.set",
                            "config": {"teleop": {"single_q_home": up_pose}},
                        }
                    )
                    self.assertTrue(inact_rep["ok"], inact_rep)
                    self.assertEqual(len(live_state["calls"]), calls_before)
                    self.assertEqual(live_state["home"], home2)
                    self.assertEqual(bridge.snapshot()["teleop"]["single_q_home"], up_pose)
                    await bridge.handle_action(
                        {"action": "config.reset", "paths": ["teleop.single_q_home"]}
                    )

                    # External teleop mount mismatch rejects teleop.set_home, config.set, and config.reset
                    # BEFORE touching overrides.json or snapshot home_pose.
                    live_state["mount"] = "single_upright"
                    live_state["home_key"] = "single_q_home"
                    disk_mismatch = overrides.read_text(encoding="utf-8")
                    mm_set_home = await bridge.handle_action(
                        {"action": "teleop.set_home", "home_pose": [-0.7] * 7}
                    )
                    self.assertFalse(mm_set_home["ok"])
                    self.assertEqual(mm_set_home["code"], "MountMismatch")
                    self.assertEqual(overrides.read_text(encoding="utf-8"), disk_mismatch)
                    self.assertEqual(bridge.snapshot()["teleop"]["home_pose"], home2)

                    mm_cfg_set = await bridge.handle_action(
                        {
                            "action": "config.set",
                            "config": {"teleop": {"q_home": [-0.7] * 7}},
                        }
                    )
                    self.assertFalse(mm_cfg_set["ok"])
                    self.assertEqual(mm_cfg_set["code"], "MountMismatch")
                    self.assertEqual(overrides.read_text(encoding="utf-8"), disk_mismatch)
                    self.assertEqual(bridge.snapshot()["teleop"]["home_pose"], home2)

                    mm_cfg_rst = await bridge.handle_action(
                        {"action": "config.reset", "paths": ["teleop.q_home"]}
                    )
                    self.assertFalse(mm_cfg_rst["ok"])
                    self.assertEqual(mm_cfg_rst["code"], "MountMismatch")
                    self.assertEqual(overrides.read_text(encoding="utf-8"), disk_mismatch)
                    self.assertEqual(bridge.snapshot()["teleop"]["home_pose"], home2)
                    live_state["mount"] = "single_side"
                    live_state["home_key"] = "q_home"

                    # Out-of-range rejected by live teleop RPC before persisting or mutating snapshot.
                    disk_oor = overrides.read_text(encoding="utf-8")
                    oor_set_home = await bridge.handle_action(
                        {"action": "teleop.set_home", "home_pose": [6.0, 0.3, 0.0, -1.2, 0.0, 0.0, 0.0]}
                    )
                    self.assertFalse(oor_set_home["ok"])
                    self.assertEqual(oor_set_home["code"], "OutOfRange")
                    self.assertEqual(live_state["home"], home2)
                    self.assertEqual(overrides.read_text(encoding="utf-8"), disk_oor)
                    self.assertEqual(bridge.snapshot()["teleop"]["home_pose"], home2)

                    oor_cfg_set = await bridge.handle_action(
                        {
                            "action": "config.set",
                            "config": {"teleop": {"q_home": [0.0, 0.3, 0.0, 0.5, 0.0, 0.0, 0.0]}},
                        }
                    )
                    self.assertFalse(oor_cfg_set["ok"])
                    self.assertEqual(oor_cfg_set["code"], "OutOfRange")
                    self.assertEqual(live_state["home"], home2)
                    self.assertEqual(overrides.read_text(encoding="utf-8"), disk_oor)
                    self.assertEqual(bridge.snapshot()["teleop"]["home_pose"], home2)

                    # config.set pushes gripper TCP offset live when idle.
                    tcp_ok = await bridge.handle_action(
                        {
                            "action": "config.set",
                            "config": {"effector": {"gripper_tcp_offset": [0.0, 0.0, 0.1627]}},
                        }
                    )
                    self.assertTrue(tcp_ok["ok"], tcp_ok)
                    self.assertTrue(tcp_ok["result"]["teleop_updated"])
                    self.assertEqual(live_state["tcp"], [0.0, 0.0, 0.1627])
                    self.assertEqual(
                        bridge.snapshot()["effector"]["tcp_offset"], [0.0, 0.0, 0.1627]
                    )

                    # Refuses with Busy when teleop rejects tcp_offset mid-grip, leaving disk untouched.
                    live_state["busy"] = True
                    disk_tcp = overrides.read_text(encoding="utf-8")
                    tcp_busy = await bridge.handle_action(
                        {
                            "action": "config.set",
                            "config": {"effector": {"gripper_tcp_offset": [0.0, 0.0, 0.2]}},
                        }
                    )
                    self.assertFalse(tcp_busy["ok"])
                    self.assertEqual(tcp_busy["code"], "Busy")
                    self.assertEqual(live_state["tcp"], [0.0, 0.0, 0.1627])
                    self.assertEqual(overrides.read_text(encoding="utf-8"), disk_tcp)
                    live_state["busy"] = False

                    # Pending machine.mount restart + teleop.set_home warns and leaves upright default intact.
                    pend_rep = await bridge.handle_action(
                        {
                            "action": "config.set",
                            "config": {"machine": {"mount": "single_upright"}},
                        }
                    )
                    self.assertTrue(pend_rep["ok"], pend_rep)
                    self.assertIn("machine.mount", pend_rep["result"]["pending_restart"])
                    self.assertEqual(
                        bridge.snapshot()["teleop"]["pending_mount"], "single_upright"
                    )
                    side_after_pend = [-1.05, 0.15, 0.0, -1.45, 0.0, 0.05, 0.0]
                    rep_pend_home = await bridge.handle_action(
                        {"action": "teleop.set_home", "home_pose": side_after_pend}
                    )
                    self.assertTrue(rep_pend_home["ok"], rep_pend_home)
                    self.assertEqual(
                        rep_pend_home["result"]["setting"], "teleop.q_home"
                    )
                    self.assertEqual(
                        rep_pend_home["result"]["pending_mount"], "single_upright"
                    )
                    self.assertEqual(
                        rep_pend_home["result"]["pending_home_key"], "single_q_home"
                    )
                    self.assertTrue(rep_pend_home["result"]["warning"])
                    warn_events = [
                        e
                        for e in bridge.snapshot()["events"]
                        if e["code"] == "home_pose_pending_mount_warning"
                    ]
                    self.assertTrue(warn_events)
                    saved_json = json.loads(overrides.read_text(encoding="utf-8"))
                    self.assertIn("teleop.q_home", saved_json)
                    self.assertNotIn("teleop.single_q_home", saved_json)
                    restarted_cfg = Config.from_env(
                        bridge._base_env, overrides_path=overrides
                    )
                    self.assertEqual(restarted_cfg.teleop_mount, "single_upright")
                    self.assertEqual(
                        restarted_cfg.effective_home_pose(),
                        (
                            restarted_cfg.default_home_pose("single_q_home"),
                            "yaml" if restarted_cfg.teleop_yaml_loaded else "default",
                        ),
                    )

                    # reset=True on teleop.set_home reverts live teleop to default pose.
                    rep_rst = await bridge.handle_action(
                        {"action": "teleop.set_home", "reset": True}
                    )
                    self.assertTrue(rep_rst["ok"], rep_rst)
                    self.assertTrue(rep_rst["result"]["teleop_updated"])
                    self.assertEqual(
                        live_state["home"], list(bridge.cfg.default_home_pose())
                    )

                    # config.reset on gripper_tcp_offset reverts live teleop as well.
                    rst_cfg = await bridge.handle_action(
                        {"action": "config.reset", "paths": ["effector.gripper_tcp_offset"]}
                    )
                    self.assertTrue(rst_cfg["ok"], rst_cfg)
                    self.assertTrue(rst_cfg["result"]["teleop_updated"])
                    self.assertEqual(live_state["tcp"], [0.0, 0.0, 0.0])
                finally:
                    queryable.undeclare()


if __name__ == "__main__":
    unittest.main()
