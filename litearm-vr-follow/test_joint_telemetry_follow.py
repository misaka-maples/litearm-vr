#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Follow 侧实时关节角流单测（纯 Python 标准库，无硬件 / 无第三方包依赖）。

验证：
  1. STM32 跟随服务按固件 `seq` 原生更新事件发布 `real_measured`（相同 `seq` 绝不重复发），
     超时无新 `seq` 转 `stale`（`valid=False, q=None`），链路异常转 `disconnected`，
     断轴故障转 `fault`，绝不用缓存旧值冒充新反馈。
  2. STM32 / SDK 两版服务在 `q` / `hold` 命令下正确发布 `follow_command`（含 `upstream_seq`
     与发送失败 `send_failed` 标记），并从遥操握手自动学习臂标识（`left`/`right`、`arm_id`）。
  3. 有界队列溢出与慢/卡死 TCP 订阅客户端绝不阻塞发布端，丢帧计数准确，JSON 行帧无粘包撕裂。
  4. `teleop` 与 `follow` 两份独立部署的 `joint_stream.py` 保持逐字节一致。
"""
import ast
import json
import math
from pathlib import Path
import socket
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

from joint_stream import (
    AsyncJointPublisher,
    JointStreamSubscriber,
    STREAM_FOLLOW_COMMAND,
    STREAM_REAL_MEASURED,
    TimelineAligner,
    joints_topic,
    validate_record,
)
from measured_state import sdk_response

HERE = Path(__file__).resolve().parent


def _load_server_class(filename: str, **deps):
    tree = ast.parse((HERE / filename).read_text(encoding="utf-8"))
    node = next(
        n for n in tree.body
        if isinstance(n, ast.ClassDef) and n.name == "ArmFollowServer"
    )
    def _to7(v):
        try:
            vals = [float(x) for x in v]
        except (TypeError, ValueError):
            return None
        return vals if len(vals) == 7 else None

    ns = {
        "sdk_response": sdk_response,
        "LiteArmError": RuntimeError,
        "json": json,
        "math": math,
        "socket": socket,
        "threading": threading,
        "time": time,
        "_to7": _to7,
        **deps,
    }
    exec(compile(ast.Module(body=[node], type_ignores=[]), filename, "exec"), ns)
    return ns["ArmFollowServer"]


class FakeStm32Backend:
    """模拟 Stm32Arm 的无锁缓存帧读取与流式指令接口。"""

    def __init__(self):
        self._lock = threading.Lock()
        self.seq = 10
        self.ts_s = time.monotonic()
        self.q = [0.1, -0.2, 0.3, -0.4, 0.5, -0.6, 0.7]
        self.n = 7
        self.joint_fault = 0
        self.link_err = None
        self.sent_jf = []
        self.sent_js = []
        self.fail_send = False
        self.fail_stop = False

    def get_joint_limits(self):
        return ([-2.5] * 7, [2.5] * 7)

    def read_feedback_frame(self):
        with self._lock:
            if self.link_err is not None:
                return (None, None, None, 0, 0, self.link_err)
            return (
                self.seq,
                self.ts_s,
                list(self.q),
                self.n,
                self.joint_fault,
                None,
            )

    def measured_state(self, request_id):
        with self._lock:
            valid = self.link_err is None and self.joint_fault == 0 and self.n == 7
            return {
                "ok": True,
                "cmd": "state",
                "request_id": request_id,
                "valid": valid,
                "q": list(self.q) if valid else None,
                "age_s": 0.01 if valid else None,
            }

    def get_state(self):
        with self._lock:
            return {
                "seq": self.seq,
                "mode": 4,
                "mode_name": "MIT_ALL",
                "flags": [],
                "n": self.n,
                "enabled": True,
                "joint_fault": self.joint_fault,
                "joints": [(x, 0.0, 0.0, 30.0, 31.0, 0) for x in self.q],
            }

    def get_q(self):
        with self._lock:
            return list(self.q)

    def enable(self):
        return True

    def home(self):
        return True

    def movej(self, q7, sp=0.5):
        return True

    def emergency(self):
        if self.fail_stop:
            raise RuntimeError("serial emergency error")

    def move_js_stream(self, q7, dq7):
        if self.fail_send:
            raise RuntimeError("move_js ACK timeout")
        self.sent_js.append(list(q7))

    def joint_follow_stream(self, q7, dq7, kp7, kd7):
        if self.fail_send:
            raise RuntimeError("serial write failed")
        self.sent_jf.append(list(q7))


class FollowJointTelemetryTests(unittest.TestCase):
    def test_joint_stream_files_stay_in_sync(self):
        follow_copy = (HERE / "joint_stream.py").read_text(encoding="utf-8")
        teleop_copy = (
            HERE.parent
            / "litearm-vr-teleop"
            / "teleop"
            / "src"
            / "litearm_teleop"
            / "joint_stream.py"
        ).read_text(encoding="utf-8")
        self.assertEqual(follow_copy, teleop_copy)
        self.assertEqual(joints_topic("armB"), "litearm/v4/armB/vr_joints")

    def test_stm32_native_seq_freshness_stale_fault_and_disconnect(self):
        fake_hw = FakeStm32Backend()
        cls = _load_server_class(
            "arm_follow_server_stm32.py",
            Stm32Arm=lambda *a, **kw: fake_hw,
        )
        collected = []
        got_event = threading.Event()

        def on_sample(rec):
            collected.append(rec)
            got_event.set()

        pub = AsyncJointPublisher(
            arm_id="armA", zenoh_enabled=False, on_sample=on_sample
        ).start()
        server = cls(
            "/dev/fake0",
            mode="jf",
            joint_publisher=pub,
            default_arm="left",
        )
        try:
            # 1) 首帧有效状态到达
            deadline = time.monotonic() + 1.0
            while not any(r["stream"] == STREAM_REAL_MEASURED for r in collected):
                if time.monotonic() >= deadline:
                    self.fail("timed out waiting for initial real_measured sample")
                time.sleep(0.01)

            time.sleep(0.05)
            meas_initial = [r for r in collected if r["stream"] == STREAM_REAL_MEASURED]
            # 固件 seq 未变时绝不能把同一帧缓存重复当成新样本连发
            self.assertEqual(len(meas_initial), 1)
            self.assertTrue(meas_initial[0]["valid"])
            self.assertEqual(meas_initial[0]["hw_seq"], 10)
            self.assertEqual(meas_initial[0]["q"], fake_hw.q)

            # 2) 模拟固件推进两帧（其中跳过 seq=11，触发 hw_gap=1）
            with fake_hw._lock:
                fake_hw.seq = 12
                fake_hw.q = [0.2] * 7
                fake_hw.ts_s = time.monotonic()

            deadline = time.monotonic() + 1.0
            while len([r for r in collected if r["stream"] == STREAM_REAL_MEASURED]) < 2:
                if time.monotonic() >= deadline:
                    self.fail("timed out waiting for advanced seq sample")
                time.sleep(0.01)
            second = [r for r in collected if r["stream"] == STREAM_REAL_MEASURED][1]
            self.assertTrue(second["valid"])
            self.assertEqual(second["hw_seq"], 12)
            self.assertEqual(second["meta"]["hw_gap"], 1)

            # 3) 模拟超过 250ms 无新 seq → 必须发出 valid=False, q=None, state="stale"
            with fake_hw._lock:
                fake_hw.ts_s = time.monotonic() - 0.35
            # 强制让上一次新鲜时间过期
            time.sleep(0.30)
            stale_samples = [
                r for r in collected
                if r["stream"] == STREAM_REAL_MEASURED and r["state"] == "stale"
            ]
            self.assertGreaterEqual(len(stale_samples), 1)
            self.assertFalse(stale_samples[-1]["valid"])
            self.assertIsNone(stale_samples[-1]["q"])

            # 4) 模拟断轴故障 → valid=False, q=None, state="fault"
            with fake_hw._lock:
                fake_hw.seq = 13
                fake_hw.ts_s = time.monotonic()
                fake_hw.joint_fault = 1 << 2
            deadline = time.monotonic() + 1.0
            while not any(
                r["stream"] == STREAM_REAL_MEASURED and r["state"] == "fault"
                for r in collected
            ):
                if time.monotonic() >= deadline:
                    self.fail("timed out waiting for fault marker")
                time.sleep(0.01)
            fault_rec = [
                r for r in collected
                if r["stream"] == STREAM_REAL_MEASURED and r["state"] == "fault"
            ][-1]
            self.assertFalse(fault_rec["valid"])
            self.assertIsNone(fault_rec["q"])

            # 5) 模拟串口断开 → valid=False, q=None, state="disconnected"
            with fake_hw._lock:
                fake_hw.link_err = "USB disconnected"
            deadline = time.monotonic() + 1.0
            while not any(
                r["stream"] == STREAM_REAL_MEASURED and r["state"] == "disconnected"
                for r in collected
            ):
                if time.monotonic() >= deadline:
                    self.fail("timed out waiting for disconnected marker")
                time.sleep(0.01)
            disc_rec = [
                r for r in collected
                if r["stream"] == STREAM_REAL_MEASURED and r["state"] == "disconnected"
            ][-1]
            self.assertFalse(disc_rec["valid"])
            self.assertIsNone(disc_rec["q"])

            # 6) 遥操命令自动同步臂身份 + follow_command 发布（正常、发送失败、hold）
            fake_hw.link_err = None
            fake_hw.joint_fault = 0
            self.assertTrue(
                server.handle({"cmd": "start", "arm": "right", "arm_id": "armB"})["ok"]
            )
            # 空闲侧线程（如单臂模式下的 left 轮询）发只读 state/ping 绝不能把臂标识篡改回 left
            state_reply = server.handle(
                {"cmd": "state", "request_id": 9, "arm": "left", "arm_id": "armIdle"}
            )
            self.assertIn("server_mono_ns", state_reply)
            self.assertIn("server_boot_id", state_reply)
            server.handle({"cmd": "ping", "arm": "left", "arm_id": "armIdle"})
            self.assertEqual(server._arm_name, "right")
            self.assertEqual(server._arm_id, "armB")

            self.assertTrue(
                server.handle({"cmd": "q", "q": [0.15] * 7, "seq": 77})["ok"]
            )
            fake_hw.fail_send = True
            self.assertFalse(
                server.handle({"cmd": "q", "q": [0.25] * 7, "seq": 78})["ok"]
            )
            fake_hw.fail_send = False
            self.assertTrue(server.handle({"cmd": "hold"})["ok"])
        finally:
            server.request_shutdown()
            pub.close()

        follow_cmds = [r for r in collected if r["stream"] == STREAM_FOLLOW_COMMAND]
        self.assertGreaterEqual(len(follow_cmds), 3)
        self.assertEqual(follow_cmds[0]["arm"], "right")
        self.assertEqual(follow_cmds[0]["arm_id"], "armB")
        self.assertTrue(follow_cmds[0]["valid"])
        self.assertEqual(follow_cmds[0]["upstream_seq"], 77)
        self.assertIsNotNone(follow_cmds[0]["q"])

        self.assertFalse(follow_cmds[1]["valid"])
        self.assertEqual(follow_cmds[1]["state"], "send_failed")
        self.assertEqual(follow_cmds[1]["upstream_seq"], 78)
        self.assertIsNone(follow_cmds[1]["q"])

        self.assertFalse(follow_cmds[2]["valid"])
        self.assertEqual(follow_cmds[2]["state"], "hold")
        self.assertIsNone(follow_cmds[2]["q"])

        for rec in collected:
            self.assertTrue(validate_record(rec), rec)

    def test_sdk_feedback_freshness_and_target_provider(self):
        fake_sdk_arm = Mock()
        fake_sdk_arm.config_info = {}
        fake_sdk_arm.state = "following"
        state_box = {
            "q": [0.05] * 7,
            "fault": [],
            "feedback": {
                "joints": [
                    {"fresh": True, "age_s": 0.004, "received": 1}
                    for _ in range(7)
                ]
            },
        }
        fake_sdk_arm.get_state.side_effect = lambda: state_box

        cls = _load_server_class(
            "arm_follow_server_sdk.py",
            Arm=Mock(return_value=fake_sdk_arm),
            ArmState=SimpleNamespace(DISCONNECTED="disconnected"),
            default_config_path=lambda: "default.yaml",
        )
        collected = []
        pub = AsyncJointPublisher(
            arm_id="armA", zenoh_enabled=False, on_sample=collected.append
        ).start()
        server = cls(config="test.yaml", joint_publisher=pub, arm_name=None)
        try:
            deadline = time.monotonic() + 1.0
            while not any(r["stream"] == STREAM_REAL_MEASURED for r in collected):
                if time.monotonic() >= deadline:
                    self.fail("timed out waiting for SDK real_measured")
                time.sleep(0.01)

            # 令一轴 fresh=False → 必须转为 stale, q=None
            state_box = {
                "state": "following",
                "q": [0.99] * 7,
                "fault": [],
                "feedback": {
                    "joints": [
                        {"fresh": (i != 3), "age_s": 0.01, "received": 2}
                        for i in range(7)
                    ]
                },
            }
            deadline = time.monotonic() + 1.0
            while not any(
                r["stream"] == STREAM_REAL_MEASURED and r["state"] == "stale"
                for r in collected
            ):
                if time.monotonic() >= deadline:
                    self.fail("timed out waiting for SDK stale marker")
                time.sleep(0.01)

            server.handle({"cmd": "q", "q": [0.3] * 7, "seq": 12, "arm": "right"})
            server.handle({"cmd": "state", "request_id": 5, "arm": "left"})
            server.handle({"cmd": "ping", "arm": "left"})
            self.assertEqual(server._arm_name, "right")
            provided = server._target_provider()
            self.assertEqual(provided, ([0.3] * 7, None))
        finally:
            server._shutdown.set()
            pub.close()

        stale = [
            r for r in collected
            if r["stream"] == STREAM_REAL_MEASURED and r["state"] == "stale"
        ][-1]
        self.assertFalse(stale["valid"])
        self.assertIsNone(stale["q"])
        fcmd = [r for r in collected if r["stream"] == STREAM_FOLLOW_COMMAND][-1]
        self.assertTrue(fcmd["valid"])
        self.assertEqual(fcmd["upstream_seq"], 12)
        self.assertEqual(fcmd["arm"], "right")

    def test_slow_tcp_subscriber_and_ring_overflow_never_block_control_loop(self):
        pub = AsyncJointPublisher(
            arm_id="armA",
            queue_size=16,
            zenoh_enabled=False,
            tcp_listen="127.0.0.1:0",
            client_line_limit=6,
        ).start()
        host, port = pub.tcp_address
        stalled_sock = socket.create_connection((host, port), timeout=1.0)
        try:
            # 缩窄慢客户端接收缓冲并完全不调用 recv()
            stalled_sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 2048)
            fast_sub = JointStreamSubscriber(
                zenoh_enabled=False,
                tcp_endpoints=[f"{host}:{port}"],
            ).start()
            try:
                # 等两边都完成 accept
                time.sleep(0.06)
                t0 = time.monotonic()
                for i in range(600):
                    pub.publish(
                        STREAM_REAL_MEASURED,
                        "left",
                        [0.001 * i] * 7,
                        valid=True,
                        state="ok",
                    )
                elapsed_ms = (time.monotonic() - t0) * 1000.0
                # 600 次控制线程 publish 必须在数毫秒内无阻塞返回
                self.assertLess(elapsed_ms, 50.0)

                received = []
                deadline = time.monotonic() + 1.0
                while time.monotonic() < deadline:
                    item = fast_sub.recv(timeout=0.05)
                    if item is None:
                        if received:
                            break
                        continue
                    received.append(item)
                self.assertGreater(len(received), 0)
                for rec in received:
                    self.assertTrue(validate_record(rec))
                # 队列有界或慢客户端丢行至少有一层发生了统计，绝不卡死
                self.assertGreater(pub.dropped_count + pub.tcp_client_drops, 0)
            finally:
                fast_sub.close()
        finally:
            stalled_sock.close()
            pub.close()

    def test_cross_host_timeline_aligner_uses_peer_offset_not_raw_mono(self):
        aligner = TimelineAligner()
        # 主机 A (teleop): mono 位于 100s
        rec_a = {
            "stream": "sim_command",
            "arm": "left",
            "seq": 1,
            "boot_id": "hostA_boot",
            "ts_mono_ns": 100_000_000_000,
            "ts_wall_ns": 1_700_000_100_000_000_000,
            "peer_boot_id": "hostB_boot",
            "peer_offset_ns": -400_000_000_000,  # hostA_mono - hostB_mono = -400s
            "valid": True,
            "state": "ok",
            "q": [0.0] * 7,
        }
        # 主机 B (follow): 晚 15ms 采样，但其本机 mono 位于 500.015s
        rec_b = {
            "stream": "real_measured",
            "arm": "left",
            "seq": 1,
            "boot_id": "hostB_boot",
            "ts_mono_ns": 500_015_000_000,
            "ts_wall_ns": 1_700_000_105_000_000_000,  # 即使墙钟差了 5s，RTT 偏移仍精确对齐
            "valid": True,
            "state": "ok",
            "q": [0.0] * 7,
        }
        aligner.prepare_batch([rec_a, rec_b])
        self.assertAlmostEqual(aligner.align_s(rec_a), 0.0, places=6)
        self.assertAlmostEqual(aligner.align_s(rec_b), 0.015, places=6)

    def test_stm32_tcp_hold_send_error_does_not_wedge_tcp_clients(self):
        """端到端 TCP 复现 Issue #48：`js` 模式下 `hold` 抛错绝不能锁死后续 `ping`/`state`/`home`/`stop`。"""
        fake_hw = FakeStm32Backend()
        cls = _load_server_class(
            "arm_follow_server_stm32.py",
            Stm32Arm=lambda *a, **kw: fake_hw,
        )
        collected = []
        pub = AsyncJointPublisher(
            arm_id="armA", zenoh_enabled=False, on_sample=collected.append
        ).start()
        server = cls(
            "/dev/fake0",
            mode="js",
            joint_publisher=pub,
            default_arm="left",
        )

        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as probe:
            probe.bind(("127.0.0.1", 0))
            tcp_port = probe.getsockname()[1]

        serve_thread = threading.Thread(
            target=server.serve, args=("127.0.0.1", tcp_port), daemon=True
        )
        serve_thread.start()

        def rpc(raw_payload: str) -> dict:
            with socket.create_connection(("127.0.0.1", tcp_port), timeout=1.0) as conn:
                conn.settimeout(1.0)
                conn.sendall((raw_payload + "\n").encode("utf-8"))
                stream = conn.makefile("r", encoding="utf-8")
                line = stream.readline()
                self.assertTrue(line, f"no reply for {raw_payload}")
                return json.loads(line)

        try:
            deadline = time.monotonic() + 2.0
            while time.monotonic() < deadline:
                try:
                    if rpc('{"cmd":"ping"}').get("ok"):
                        break
                except OSError:
                    time.sleep(0.02)

            self.assertTrue(rpc('{"cmd":"start"}')["ok"])
            self.assertTrue(
                rpc('{"cmd":"q","q":[0.1,-0.1,0.2,-0.2,0.3,-0.3,0.4],"seq":11}')["ok"]
            )

            # 松开 grip 触发 bridge 下发 hold，同时串口 move_js_stream 抛 LiteArmError
            fake_hw.fail_send = True
            hold_resp = rpc('{"cmd":"hold"}')
            self.assertFalse(hold_resp["ok"])
            self.assertEqual(hold_resp["cmd"], "hold")
            self.assertIn("move_js ACK timeout", hold_resp["error"])

            # 后续来自 bridge / status_aggregator / teleop 的新连接必须照常秒回，且线程不堆积
            self.assertTrue(rpc('{"cmd":"ping"}')["ok"])
            self.assertTrue(rpc('{"cmd":"state","request_id":42}')["valid"])
            self.assertTrue(rpc('{"cmd":"home"}')["ok"])

            # 非 dict JSON 与命令抛错也必须回标准错误 JSON，不断链无死锁
            self.assertFalse(rpc('"not_an_object"')["ok"])
            fake_hw.fail_stop = True
            stop_err = rpc('{"cmd":"stop"}')
            self.assertFalse(stop_err["ok"])
            self.assertIn("serial emergency error", stop_err["error"])
            fake_hw.fail_stop = False
            self.assertTrue(rpc('{"cmd":"stop"}')["ok"])

            deadline = time.monotonic() + 1.0
            while not any(
                r["stream"] == STREAM_FOLLOW_COMMAND and r["state"] == "send_failed"
                for r in collected
            ):
                if time.monotonic() >= deadline:
                    self.fail("missing send_failed follow_command telemetry on hold error")
                time.sleep(0.01)
        finally:
            server.request_shutdown()
            serve_thread.join(timeout=2.0)
            pub.close()


if __name__ == "__main__":
    unittest.main()
