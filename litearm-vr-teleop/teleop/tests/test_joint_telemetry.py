#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""多路实时关节角发布（Issue #43）全链路集成测试。

覆盖：
  1. 单臂侧装(left) / 单臂正装(right) / 双臂(left+right) 纯仿真模式下的三路发布，
     验证 `ik`（外层限速前解算角）与 `sim_current`/`sim_command` 的物理区分、
     未握持/回零/持位时的 `valid=False, q=None` 语义，以及 ROS2 `/joint_states` 不回归。
  2. 真机桥接模式（`TeleopBridge` + `RealArmClient` + TCP Follow 桩）经真实 Zenoh
     (`litearm/v4/{arm_id}/vr_joints`) 汇聚全部四路（+ `follow_command` 第五路），
     含 `upstream_seq` 关联、跨机 RTT 时钟偏移校准、断连识别。
  3. 最小订阅示例 `joint_subscribe_example.py` 与录制/回放/统计/交互式 HTML 叠图工具
     `joint_telemetry_tool.py`（验证缺帧跳号、过期、断连在叠图数据集中严格断开且带异常标注）。
"""
from __future__ import annotations

import importlib.util
import io
import json
from pathlib import Path
import socket
import tempfile
import threading
import time
import unittest
from contextlib import redirect_stdout
from unittest.mock import Mock

import numpy as np

from litearm_teleop.joint_stream import (
    FOUR_STREAMS,
    STREAM_FOLLOW_COMMAND,
    STREAM_IK,
    STREAM_REAL_MEASURED,
    STREAM_SIM_COMMAND,
    STREAM_SIM_CURRENT,
    AsyncJointPublisher,
    JointStreamSubscriber,
    joints_topic,
    validate_record,
)
from litearm_teleop.teleop_sim import LiteArmTeleopSim

TELEOP_ROOT = Path(__file__).resolve().parents[1]
SCRIPTS_DIR = TELEOP_ROOT / "scripts"


def _load_script(module_name: str, filename: str):
    path = SCRIPTS_DIR / filename
    spec = importlib.util.spec_from_file_location(module_name, path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


_WS_SERVER = _load_script("_ws_server_jt", "ws_echo_server.py")
_REAL_CLIENT = _load_script("_real_client_jt", "real_arm_client.py")
_SUB_EXAMPLE = _load_script("_sub_example_jt", "joint_subscribe_example.py")
_TOOL = _load_script("_telemetry_tool_jt", "joint_telemetry_tool.py")


def _free_tcp_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        s.bind(("127.0.0.1", 0))
        return int(s.getsockname()[1])


def _vr_frame(left=None, right=None):
    out = {}
    if left is not None:
        out["leftController"] = left
    if right is not None:
        out["rightController"] = right
    return out


def _ctrl(x=0.0, y=0.0, z=0.0, grip=True, a_btn=False):
    return {
        "tracked": True,
        "gripActive": grip,
        "trigger": 0.0,
        "aButton": a_btn,
        "position": {"x": float(x), "y": float(y), "z": float(z)},
        "quaternion": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0},
    }


class _MiniFollowTcpStub:
    """带自身关节流发布的轻量真机跟随 TCP 桩，用于真机模式四路端到端测试。"""

    def __init__(self, follow_pub: AsyncJointPublisher, arm_side: str = "left"):
        self._pub = follow_pub
        self._arm = arm_side
        self._arm_id = follow_pub.arm_id
        self._q_meas = [-1.5708, 0.6, 0.0, -1.7, 0.0, 0.0, 0.0]
        self._q_cmd = list(self._q_meas)
        self._srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self._srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._srv.bind(("127.0.0.1", 0))
        self._srv.listen(4)
        self._srv.settimeout(0.2)
        self.port = int(self._srv.getsockname()[1])
        self._stop = threading.Event()
        self._conns = []
        self._accept_thread = threading.Thread(target=self._accept_loop, daemon=True)
        self._meas_thread = threading.Thread(target=self._meas_loop, daemon=True)

    def start(self):
        self._accept_thread.start()
        self._meas_thread.start()
        return self

    def _meas_loop(self):
        hw_seq = 1
        while not self._stop.wait(0.01):
            self._pub.publish(
                STREAM_REAL_MEASURED,
                self._arm,
                self._q_meas,
                valid=True,
                state="ok",
                arm_id=self._arm_id,
                hw_seq=hw_seq,
                ts_kind="host_recv",
            )
            hw_seq += 1

    def _accept_loop(self):
        while not self._stop.is_set():
            try:
                conn, _ = self._srv.accept()
            except socket.timeout:
                continue
            except OSError:
                break
            self._conns.append(conn)
            threading.Thread(target=self._conn_loop, args=(conn,), daemon=True).start()

    def _conn_loop(self, conn: socket.socket):
        buf = b""
        with conn:
            while not self._stop.is_set():
                try:
                    data = conn.recv(4096)
                except OSError:
                    break
                if not data:
                    break
                buf += data
                while b"\n" in buf:
                    line, buf = buf.split(b"\n", 1)
                    if not line.strip():
                        continue
                    msg = json.loads(line.decode("utf-8"))
                    cmd = msg.get("cmd")
                    if msg.get("arm") in ("left", "right"):
                        self._arm = msg["arm"]
                    if cmd == "state":
                        resp = {
                            "ok": True,
                            "cmd": "state",
                            "request_id": msg.get("request_id"),
                            "valid": True,
                            "q": list(self._q_meas),
                            "cmd_q": list(self._q_cmd),
                            "age_s": 0.005,
                            "server_mono_ns": time.monotonic_ns(),
                            "server_boot_id": "follow_sim_boot",
                        }
                    elif cmd == "start":
                        resp = {"ok": True, "cmd": "start", "q": list(self._q_meas)}
                    elif cmd == "q":
                        self._q_cmd = [float(v) for v in msg["q"]]
                        self._q_meas = list(self._q_cmd)
                        self._pub.publish(
                            STREAM_FOLLOW_COMMAND,
                            self._arm,
                            self._q_cmd,
                            valid=True,
                            state="ok",
                            arm_id=self._arm_id,
                            upstream_seq=msg.get("seq"),
                        )
                        resp = {"ok": True, "cmd": "q"}
                    else:
                        resp = {"ok": True, "cmd": cmd}
                    try:
                        conn.sendall((json.dumps(resp) + "\n").encode("utf-8"))
                    except OSError:
                        return

    def drop_connections(self):
        for c in list(self._conns):
            try:
                c.shutdown(socket.SHUT_RDWR)
                c.close()
            except OSError:
                pass
        try:
            self._srv.close()
        except OSError:
            pass

    def close(self):
        self._stop.set()
        self.drop_connections()
        self._accept_thread.join(timeout=1.0)
        self._meas_thread.join(timeout=1.0)


class JointTelemetryIntegrationTests(unittest.TestCase):
    def test_pure_sim_single_and_dual_arms_ik_vs_governor_and_ros2_intact(self):
        # 1) 单臂侧装（left）与单臂正装（right）：验证 ik 解算角区别于外层限速后的仿真角，且 ROS2 不回归
        for side_flag, expected_side in ((True, "left"), (False, "right")):
            samples = []
            pub = AsyncJointPublisher(
                arm_id="armA", zenoh_enabled=False, on_sample=samples.append
            ).start()
            ros_mock = Mock()
            sim = LiteArmTeleopSim(dual=False, viewer="none", side=side_flag, ik_backend="pybullet")
            bridge = _WS_SERVER.TeleopBridge(sim, ros_pub=ros_mock, joint_pub=pub)
            try:
                t = 100.0
                # 空闲一拍：ik / sim_command 应为 valid=False, q=None, state=idle；sim_current 为 valid=True
                bridge.tick(t)
                # 按下 grip 并给一个较大位移（8 cm），使外层关节限速器生效，从而区分 ik 与 sim_current
                key = "leftController" if expected_side == "left" else "rightController"
                with unittest.mock.patch.object(_WS_SERVER.time, "monotonic", return_value=t):
                    bridge.handle_frame({key: _ctrl(0.0, 0.0, 0.0, grip=True)})
                t += 1.0 / 60.0
                with unittest.mock.patch.object(_WS_SERVER.time, "monotonic", return_value=t):
                    bridge.handle_frame({
                        key: _ctrl(0.08, 0.05, -0.06, grip=True),
                        "timestamp": 1712345678901,
                    })
                bridge.tick(t)

                # 按下 A 键平滑回零：回零不是 IK 解算，ik 应变为 valid=False, state=homing
                t += 1.0 / 60.0
                with unittest.mock.patch.object(_WS_SERVER.time, "monotonic", return_value=t):
                    bridge.handle_frame({
                        key: _ctrl(0.08, 0.05, -0.06, grip=False, a_btn=True),
                        "timestamp": 1712345678918,
                    })
                t += 1.0 / 60.0
                bridge.tick(t)
            finally:
                pub.close()
                sim.close()

            # ROS2 /joint_states 每拍均正常调用且关节名保持 joint1..joint7 不回归
            self.assertEqual(ros_mock.publish.call_count, 3)
            ros_names, ros_pos = ros_mock.publish.call_args[0]
            self.assertEqual(ros_names, [f"joint{k}" for k in range(1, 8)])
            self.assertEqual(len(ros_pos), 7)

            by_stream = {
                s: [r for r in samples if r["stream"] == s and r["arm"] == expected_side]
                for s in (STREAM_IK, STREAM_SIM_CURRENT, STREAM_SIM_COMMAND)
            }
            for s, rows in by_stream.items():
                self.assertEqual(len(rows), 3, s)
                self.assertEqual([r["seq"] for r in rows], [1, 2, 3])
                for r in rows:
                    self.assertTrue(validate_record(r))

            # 第 1 拍 idle
            self.assertFalse(by_stream[STREAM_IK][0]["valid"])
            self.assertIsNone(by_stream[STREAM_IK][0]["q"])
            self.assertTrue(by_stream[STREAM_SIM_CURRENT][0]["valid"])
            self.assertFalse(by_stream[STREAM_SIM_COMMAND][0]["valid"])

            # 第 2 拍 active 大步跟随：ik 解出的原始角步长大于经外层加减速限制后的 sim_current，并携带头显时间元数据
            ik_q2 = np.asarray(by_stream[STREAM_IK][1]["q"])
            sim_q2 = np.asarray(by_stream[STREAM_SIM_CURRENT][1]["q"])
            cmd_q2 = np.asarray(by_stream[STREAM_SIM_COMMAND][1]["q"])
            self.assertTrue(by_stream[STREAM_IK][1]["valid"])
            ik_meta2 = by_stream[STREAM_IK][1].get("meta") or {}
            self.assertEqual(ik_meta2.get("headset_ts_ms"), 1712345678901.0)
            self.assertIsInstance(ik_meta2.get("input_age_ms"), float)
            self.assertGreaterEqual(ik_meta2["input_age_ms"], 0.0)
            self.assertTrue(by_stream[STREAM_SIM_COMMAND][1]["valid"])
            np.testing.assert_allclose(sim_q2, cmd_q2, atol=1e-6)
            self.assertGreater(float(np.max(np.abs(ik_q2 - sim_q2))), 1e-3)

            # 第 3 拍 homing：ik 为 valid=False (state=homing)，sim_current/sim_command 为 valid=True
            self.assertFalse(by_stream[STREAM_IK][2]["valid"])
            self.assertEqual(by_stream[STREAM_IK][2]["state"], "homing")
            self.assertTrue(by_stream[STREAM_SIM_COMMAND][2]["valid"])
            self.assertEqual(by_stream[STREAM_SIM_COMMAND][2]["state"], "homing")

        # 2) 双臂模式：left 与 right 独立按臂标识发布，ROS2 14 轴不回归
        dual_samples = []
        pub_dual = AsyncJointPublisher(
            arm_id="armA", zenoh_enabled=False, on_sample=dual_samples.append
        ).start()
        ros_dual = Mock()
        sim_dual = LiteArmTeleopSim(dual=True, viewer="none", ik_backend="pybullet")
        bridge_dual = _WS_SERVER.TeleopBridge(sim_dual, ros_pub=ros_dual, joint_pub=pub_dual)
        try:
            t = 200.0
            with unittest.mock.patch.object(_WS_SERVER.time, "monotonic", return_value=t):
                bridge_dual.handle_frame(
                    _vr_frame(left=_ctrl(0, 0, 0, True), right=_ctrl(0, 0, 0, True))
                )
            t += 1.0 / 60.0
            with unittest.mock.patch.object(_WS_SERVER.time, "monotonic", return_value=t):
                bridge_dual.handle_frame(
                    _vr_frame(left=_ctrl(0.02, 0, 0, True), right=_ctrl(-0.02, 0, 0, True))
                )
            bridge_dual.tick(t)
        finally:
            pub_dual.close()
            sim_dual.close()

        names14, pos14 = ros_dual.publish.call_args[0]
        self.assertEqual(len(names14), 14)
        self.assertEqual(len(pos14), 14)
        for side in ("left", "right"):
            for s in (STREAM_IK, STREAM_SIM_CURRENT, STREAM_SIM_COMMAND):
                matched = [r for r in dual_samples if r["arm"] == side and r["stream"] == s]
                self.assertEqual(len(matched), 1)
                self.assertTrue(matched[0]["valid"])

    def test_real_mode_four_streams_over_live_zenoh_and_disconnect_detection(self):
        zport = _free_tcp_port()
        z_ep = f"tcp/127.0.0.1:{zport}"

        sub = JointStreamSubscriber(
            zenoh_keys=[joints_topic("armA")],
            zenoh_enabled=True,
            zenoh_mode="peer",
            zenoh_listen=z_ep,
            zenoh_connect=(),
        ).start()
        self.assertIsNone(sub.zenoh_error)

        teleop_pub = AsyncJointPublisher(
            arm_id="armA",
            zenoh_enabled=True,
            zenoh_mode="peer",
            zenoh_connect=z_ep,
        ).start()
        follow_pub = AsyncJointPublisher(
            arm_id="armA",
            zenoh_enabled=True,
            zenoh_mode="peer",
            zenoh_connect=z_ep,
        ).start()
        stub = _MiniFollowTcpStub(follow_pub, arm_side="left").start()
        sim = LiteArmTeleopSim(dual=False, viewer="none", side=True, ik_backend="pybullet")
        real_client = _REAL_CLIENT.RealArmClient(
            left_addr=f"127.0.0.1:{stub.port}",
            right_addr="127.0.0.1:9",
            joint_publisher=teleop_pub,
            arm_id="armA",
        )
        bridge = _WS_SERVER.TeleopBridge(sim, real_client=real_client, joint_pub=teleop_pub)

        received = []
        try:
            # 等待实测状态就绪与 Zenoh 拓扑收敛
            deadline = time.monotonic() + 3.0
            while real_client.get_state("left") is None and time.monotonic() < deadline:
                real_client.request_state("left")
                time.sleep(0.03)
            self.assertIsNotNone(real_client.get_state("left"))

            # 按下 grip 握手启动
            bridge.handle_frame(_vr_frame(left=_ctrl(0.0, 0.0, 0.0, grip=True)))
            deadline = time.monotonic() + 2.0
            while not bridge._engaged["left"] and time.monotonic() < deadline:
                bridge.tick()
                time.sleep(0.02)
            self.assertTrue(bridge._engaged["left"])

            # 连续遥操 6 拍，驱动四路（+ follow_command）实时发布
            for step in range(1, 7):
                bridge.handle_frame(_vr_frame(left=_ctrl(0.005 * step, 0.0, -0.004 * step, grip=True)))
                bridge.tick()
                time.sleep(0.02)

            # 主动掐断 Follow TCP 连接，验证 sim_command 发出 send_failed/disconnected 标记
            stub.drop_connections()
            time.sleep(0.03)
            real_client.send_q("left", [0.0] * 7)

            drain_until = time.monotonic() + 0.6
            while time.monotonic() < drain_until:
                item = sub.recv(timeout=0.05)
                if item is not None:
                    received.append(item)
        finally:
            real_client.close()
            stub.close()
            teleop_pub.close()
            follow_pub.close()
            sub.close()
            sim.close()

        streams_got = {r["stream"] for r in received if r["arm"] == "left"}
        for required in FOUR_STREAMS:
            self.assertIn(required, streams_got, f"missing stream {required}")
        self.assertIn(STREAM_FOLLOW_COMMAND, streams_got)

        sim_cmds_ok = [
            r for r in received
            if r["stream"] == STREAM_SIM_COMMAND and r["valid"]
        ]
        follow_cmds_ok = [
            r for r in received
            if r["stream"] == STREAM_FOLLOW_COMMAND and r["valid"]
        ]
        self.assertGreater(len(sim_cmds_ok), 0)
        self.assertGreater(len(follow_cmds_ok), 0)
        # 验证 upstream_seq 关联到了上游 sim_command 的 seq，且携带了跨机 RTT 偏移字段
        sim_seqs = {r["seq"] for r in sim_cmds_ok}
        self.assertTrue(any(r.get("upstream_seq") in sim_seqs for r in follow_cmds_ok))
        self.assertTrue(any("peer_offset_ns" in r for r in sim_cmds_ok))

        # 验证断连后的下发失败可被订阅侧明确识别
        failed_cmds = [
            r for r in received
            if r["stream"] == STREAM_SIM_COMMAND and not r["valid"]
            and r["state"] in ("send_failed", "disconnected")
        ]
        self.assertGreaterEqual(len(failed_cmds), 1)
        self.assertIsNone(failed_cmds[-1]["q"])

    def test_subscriber_example_and_record_replay_plot_tooling(self):
        with tempfile.TemporaryDirectory() as tmpdir:
            tmp = Path(tmpdir)
            rec_path = tmp / "recorded.jsonl"
            html_path = tmp / "overlay.html"

            pub = AsyncJointPublisher(
                arm_id="armA",
                zenoh_enabled=False,
                tcp_listen="127.0.0.1:0",
            ).start()
            host, port = pub.tcp_address
            endpoint = f"{host}:{port}"

            # 后台持续发送包含正常帧、人为跳号缺帧(seq 2->5)、stale 与 disconnected 的四路样本
            stop_feed = threading.Event()

            def _feeder():
                tick = 1
                rm_seq = 1
                while not stop_feed.is_set():
                    base_q = [0.1 * math.sin(tick * 0.1)] * 7
                    pub.publish(STREAM_IK, "left", base_q, valid=True, state="ok", seq=tick)
                    pub.publish(STREAM_SIM_CURRENT, "left", base_q, valid=True, state="active", seq=tick)
                    pub.publish(STREAM_SIM_COMMAND, "left", base_q, valid=True, state="ok", seq=tick)
                    phase = tick % 5
                    if phase == 2:
                        # 模拟跳号缺帧（跳过 2 个 seq）+ 过期
                        rm_seq += 3
                        pub.publish(STREAM_REAL_MEASURED, "left", None, valid=False, state="stale", seq=rm_seq)
                    elif phase == 3:
                        rm_seq += 1
                        pub.publish(STREAM_REAL_MEASURED, "left", None, valid=False, state="disconnected", seq=rm_seq)
                    else:
                        rm_seq += 1
                        pub.publish(STREAM_REAL_MEASURED, "left", base_q, valid=True, state="ok", seq=rm_seq)
                    tick += 1
                    time.sleep(0.01)

            import math
            feeder = threading.Thread(target=_feeder, daemon=True)
            feeder.start()
            try:
                # 1) 最小订阅示例 CLI
                buf = io.StringIO()
                with redirect_stdout(buf):
                    rc = _SUB_EXAMPLE.main([
                        "--no-zenoh", "--tcp", endpoint,
                        "--interval", "0", "--max-samples", "8",
                    ])
                self.assertEqual(rc, 0)
                self.assertIn("seq=", buf.getvalue())

                # 2) record CLI 录制到 JSONL
                with redirect_stdout(io.StringIO()):
                    rc = _TOOL.main([
                        "record", "--no-zenoh", "--tcp", endpoint,
                        "--out", str(rec_path), "--max-lines", "28",
                    ])
                self.assertEqual(rc, 0)
            finally:
                stop_feed.set()
                feeder.join(timeout=1.0)
                pub.close()

            recorded = _TOOL.load_jsonl(str(rec_path))
            self.assertGreaterEqual(len(recorded), 16)

            # 3) summary CLI
            sum_buf = io.StringIO()
            with redirect_stdout(sum_buf):
                self.assertEqual(_TOOL.main(["summary", "--in", str(rec_path)]), 0)
            self.assertIn("关节角流诊断摘要", sum_buf.getvalue())

            # 4) plot CLI（验证缺帧 gap、stale、disconnected 在数据集中被识别且曲线断开 q=None）
            dataset = _TOOL.build_plot_dataset(recorded, arm_filter="left")
            anomaly_kinds = {a["kind"] for a in dataset["anomalies"]}
            self.assertIn("gap", anomaly_kinds)
            self.assertIn("stale", anomaly_kinds)
            self.assertIn("disconnected", anomaly_kinds)
            rm_points = dataset["curves"][STREAM_REAL_MEASURED]
            self.assertTrue(any(pt["q"] is None for pt in rm_points))

            with redirect_stdout(io.StringIO()):
                self.assertEqual(
                    _TOOL.main(["plot", "--in", str(rec_path), "--html", str(html_path)]),
                    0,
                )
            html_text = html_path.read_text(encoding="utf-8")
            self.assertIn("real_measured", html_text)
            self.assertIn("sim_command", html_text)

            # 5) replay CLI（全速无等待回放）
            rep_buf = io.StringIO()
            with redirect_stdout(rep_buf):
                self.assertEqual(
                    _TOOL.main([
                        "replay", "--in", str(rec_path),
                        "--no-zenoh", "--speed", "0", "--stdout",
                    ]),
                    0,
                )
            replayed_lines = [
                ln for ln in rep_buf.getvalue().splitlines() if ln.startswith("{")
            ]
            self.assertEqual(len(replayed_lines), len(recorded))


if __name__ == "__main__":
    unittest.main()
