#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""固定频率插值重发（--stream-hz）与三级分级 slew 追赶的离线回归测试。

用假臂替换 Stm32Arm，不碰串口/CAN，也不依赖 litearm SDK：
  1. 收到一帧 q 后，jf 帧按 stream_hz 连续重发，目标小步推进（不是 60Hz 阶跃），
     且 follow_command 遥测同步记录插值帧；
  2. 停止发命令超过 STREAM_IDLE_TIMEOUT 后停止重发（固件看门狗 fail-soft 语义）；
  3. hold 由保活命令维持硬件重发，但不虚发活动状态 follow_command 遥测；
  4. j 模式保持「收到一帧发一帧」，不起重发线程；
  5. latch 后停止重发；
  6. 三级轴惯量分级 max_speed / max_accel 在高速拉拽反向急停时大幅缩短残余追赶时间且零超调。
"""
import ast
import math
from pathlib import Path
import threading
import time
import unittest

from joint_stream import AsyncJointPublisher, STREAM_FOLLOW_COMMAND, validate_record


def _to7(v):
    try:
        vals = [float(x) for x in v]
    except (TypeError, ValueError):
        return None
    return vals if len(vals) == 7 else None


class FakeArm:
    """Stm32Arm 的最小替身，只记录下发的帧。"""

    instances = []

    def __init__(self, port=None, transport_factory=None):
        self.n = 7
        self.sent = []
        self.movej_calls = []
        FakeArm.instances.append(self)

    def get_joint_limits(self):
        return ([-2.9] * 7, [2.9] * 7)

    def read_feedback_frame(self):
        return (1, time.monotonic(), [0.0] * 7, 7, 0, None)

    def enable(self):
        return True

    def get_state(self):
        return {"seq": 1, "mode": 0, "mode_name": "INIT", "flags": [],
                "n": 7, "enabled": True, "joint_fault": 0,
                "joints": [(0.0, 0.0, 0.0, 25.0, 25.0, 0)] * 7}

    def get_q(self):
        return [0.0] * 7

    def measured_state(self, request_id):
        return {"ok": True, "cmd": "state", "request_id": request_id,
                "valid": True, "q": [0.0] * 7, "age_s": 0.0}

    def move_j_stream(self, q, sp=0.5):
        self.sent.append(("j", time.monotonic(), list(q), []))

    def move_js_stream(self, q, dq):
        self.sent.append(("js", time.monotonic(), list(q), list(dq)))

    def joint_follow_stream(self, q, dq, kp, kd):
        self.sent.append(("jf", time.monotonic(), list(q), list(dq)))

    def send_mit_all(self, q, kp, kd):
        self.sent.append(("mit", time.monotonic(), list(q), []))

    def movej(self, q, sp=0.5):
        self.movej_calls.append(list(q))
        return True

    def emergency(self):
        return None

    def home(self, timeout=30.0):
        return True


def server_class(**dependencies):
    """Load ArmFollowServer without importing the optional hardware SDK."""
    tree = ast.parse(
        (Path(__file__).parent / "arm_follow_server_stm32.py").read_text(encoding="utf-8")
    )
    node = next(n for n in tree.body
                if isinstance(n, ast.ClassDef) and n.name == "ArmFollowServer")
    namespace = {"_to7": _to7, "LiteArmError": RuntimeError, "math": math,
                 "threading": threading, "time": time,
                 "Stm32Arm": FakeArm, **dependencies}
    exec(compile(ast.Module(body=[node], type_ignores=[]),
                 "arm_follow_server_stm32.py", "exec"), namespace)
    return namespace["ArmFollowServer"]


class StreamRateTest(unittest.TestCase):
    def setUp(self):
        FakeArm.instances.clear()
        self.cls = server_class()
        self.collected = []
        self.pub = AsyncJointPublisher(
            arm_id="armA", zenoh_enabled=False, on_sample=self.collected.append
        ).start()
        self.srv = self.cls(
            port=None, mode="jf", stream_hz=200.0, joint_publisher=self.pub
        )
        self.addCleanup(self.pub.close)
        self.addCleanup(self.srv._stop_stream)
        self.addCleanup(self.srv.request_shutdown)

    def _sent(self, kind):
        return [s for s in self.srv._arm.sent if s[0] == kind]

    def test_q_is_resampled_at_stream_rate_and_emits_telemetry(self):
        self.srv.handle({"cmd": "start"})
        self.srv.handle({"cmd": "q", "q": [0.2] * 7, "seq": 5})
        time.sleep(0.12)
        self.srv._stop_stream()

        sent = self._sent("jf")
        # 200Hz × 0.12s ≈ 24 帧；留出 CI 调度余量。
        self.assertGreaterEqual(len(sent), 12)
        self.assertLessEqual(len(sent), 45)

        qs = [s[2][0] for s in sent]
        self.assertGreater(qs[-1], qs[0])          # 目标在推进
        self.assertLessEqual(max(qs), 0.2 + 1e-9)  # 不越目标
        steps = [b - a for a, b in zip(qs, qs[1:])]
        self.assertLess(sorted(steps)[len(steps) // 2], 0.02)  # 中位步长远小于一帧跳到位
        self.assertLess(max(steps), 0.06)

        fcmds = [
            r for r in self.collected
            if r["stream"] == STREAM_FOLLOW_COMMAND and r["valid"]
        ]
        self.assertGreaterEqual(len(fcmds), 12)
        self.assertEqual(fcmds[0]["upstream_seq"], 5)
        self.assertTrue(any((r.get("meta") or {}).get("resampled") for r in fcmds[1:]))
        for rec in fcmds:
            self.assertTrue(validate_record(rec), rec)

    def test_stream_stops_without_new_commands(self):
        self.srv.handle({"cmd": "start"})
        self.srv.handle({"cmd": "q", "q": [0.1] * 7})
        time.sleep(0.1)
        time.sleep(0.35)   # > STREAM_IDLE_TIMEOUT

        n = len(self.srv._arm.sent)
        time.sleep(0.1)
        self.assertEqual(len(self.srv._arm.sent), n)

    def test_hold_keeps_streaming_with_keepalive_without_active_telemetry(self):
        self.srv.handle({"cmd": "start"})
        self.srv.handle({"cmd": "q", "q": [0.05] * 7})
        time.sleep(0.05)
        self.srv.handle({"cmd": "hold"})
        time.sleep(0.03)
        active_before = len([
            r for r in self.collected
            if r["stream"] == STREAM_FOLLOW_COMMAND and r["valid"]
        ])

        n = len(self.srv._arm.sent)
        for _ in range(4):
            time.sleep(0.06)
            self.srv.handle({"cmd": "hold"})
        self.assertGreater(len(self.srv._arm.sent), n + 5)
        active_after = len([
            r for r in self.collected
            if r["stream"] == STREAM_FOLLOW_COMMAND and r["valid"]
        ])
        self.assertEqual(active_after, active_before)

    def test_j_mode_sends_only_on_received_frames(self):
        srv = self.cls(port=None, mode="j", stream_hz=200.0)
        self.addCleanup(srv.request_shutdown)

        srv.handle({"cmd": "start"})
        srv.handle({"cmd": "q", "q": [0.1] * 7})
        time.sleep(0.1)

        sent = [s for s in srv._arm.sent if s[0] == "j"]
        self.assertEqual(len(sent), 1)

    def test_latch_stops_streaming(self):
        self.srv.handle({"cmd": "start"})
        self.srv.handle({"cmd": "q", "q": [0.1] * 7})
        time.sleep(0.08)
        self.srv.handle({"cmd": "latch"})
        time.sleep(0.05)

        n = len(self.srv._arm.sent)
        time.sleep(0.1)
        self.assertEqual(len(self.srv._arm.sent), n)

    def test_graded_slew_eliminates_fast_reversal_catchup_tail_without_overshoot(self):
        # Deterministic 200 Hz replay of a fast pull (+1.0 rad in 0.40s),
        # full reversal (-1.8 rad to -0.8 rad in 0.55s), and abrupt stop:
        # every motor tier must cut post-stop catch-up latency vs legacy
        # [2.0]*7 / [6.0]*7 without overshooting -0.8 rad.
        dt = 1.0 / 200.0
        stop_t = 0.95
        final_q = -0.8

        def run_profile(max_speed, max_accel):
            planner = self.cls.__new__(self.cls)
            planner._max_speed = list(max_speed)
            planner._max_accel = list(max_accel)
            planner._reset_slew([0.0] * 7)
            settle_t = [9.9] * 7
            settled = [False] * 7
            min_after_stop = [1e9] * 7
            for step in range(1, 500):
                t = step * dt
                if t <= 0.40:
                    tgt_q = 1.0 * 0.5 * (1.0 - math.cos(math.pi * (t / 0.40)))
                elif t <= stop_t:
                    u = (t - 0.40) / (stop_t - 0.40)
                    tgt_q = 1.0 - 1.8 * 0.5 * (1.0 - math.cos(math.pi * u))
                else:
                    tgt_q = final_q
                q7 = planner._slew_target([tgt_q] * 7, dt)
                if t > stop_t:
                    for i in range(7):
                        min_after_stop[i] = min(min_after_stop[i], q7[i])
                        if not settled[i] and abs(q7[i] - final_q) < 0.01:
                            settled[i] = True
                            settle_t[i] = t - stop_t
            return settle_t, min_after_stop

        legacy_tail, _ = run_profile([2.0] * 7, [6.0] * 7)
        graded_tail, graded_min = run_profile(
            self.cls.DEFAULT_MAX_SPEED, self.cls.DEFAULT_MAX_ACCEL
        )
        # Shoulder (J1-J2) < 50%, Elbow (J3-J4) < 35%, Wrist (J5-J7) < 15% of legacy tail
        self.assertLess(graded_tail[0], legacy_tail[0] * 0.50)
        self.assertLess(graded_tail[2], legacy_tail[2] * 0.35)
        self.assertLess(graded_tail[4], legacy_tail[4] * 0.15)
        self.assertGreater(graded_tail[0], graded_tail[2])
        self.assertGreater(graded_tail[2], graded_tail[4])
        for i in range(7):
            self.assertGreaterEqual(graded_min[i], final_q - 1e-6)


if __name__ == "__main__":
    unittest.main()
