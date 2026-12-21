#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Fixed-rate stream resend tests (--stream-hz) without hardware or litearm SDK.

Verifies:
  1. After receiving a q command, jf frames are resent at stream_hz carrying the
     full-speed clamped target (q7 == target, dq7 starts at 0 on first static
     frame or carries bounded velocity feedforward that decays when stale) and
     follow_command telemetry records both arrival and resampled frames;
  2. Stopping input beyond STREAM_IDLE_TIMEOUT (0.25 s) stops resending so the
     STM32 0.1 s watchdog fails soft;
  3. hold keeps sending keepalive frames with zero dq without active telemetry;
  4. j mode dispatches once per received frame without a resend thread;
  5. latch stops streaming.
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
    """Minimal Stm32Arm stub that records dispatched frames."""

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

    def test_q_is_resent_full_speed_at_stream_rate_and_emits_telemetry(self):
        self.srv.handle({"cmd": "start"})
        self.srv.handle({"cmd": "q", "q": [0.2] * 7, "seq": 5})
        time.sleep(0.12)
        self.srv._stop_stream()

        sent = self._sent("jf")
        # 200Hz × 0.12s ≈ 24 frames; leave CI scheduling margin.
        self.assertGreaterEqual(len(sent), 12)
        self.assertLessEqual(len(sent), 45)

        for _kind, _ts, q7, dq7 in sent:
            self.assertEqual(q7, [0.2] * 7)
            self.assertEqual(dq7, [0.0] * 7)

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
        self.assertEqual(sent[0][2], [0.1] * 7)

    def test_latch_stops_streaming(self):
        self.srv.handle({"cmd": "start"})
        self.srv.handle({"cmd": "q", "q": [0.1] * 7})
        time.sleep(0.08)
        self.srv.handle({"cmd": "latch"})
        time.sleep(0.05)

        n = len(self.srv._arm.sent)
        time.sleep(0.1)
        self.assertEqual(len(self.srv._arm.sent), n)

    def test_explicit_dq_feedforward_decays_when_stale_and_zeros_on_hold(self):
        srv = self.cls(port=None, mode="jf", stream_hz=200.0)
        self.addCleanup(srv.request_shutdown)
        srv.handle({"cmd": "start"})
        srv._stop_stream()

        bad_nan = srv.handle({"cmd": "q", "q": [0.1] * 7, "dq": [float("nan")] * 7})
        self.assertFalse(bad_nan["ok"])
        bad_len = srv.handle({"cmd": "q", "q": [0.1] * 7, "dq": [0.5] * 6})
        self.assertFalse(bad_len["ok"])

        raw_dq = [10.0, -2.0, 0.0, 1.5, 30.0, 0.0, -0.5]
        resp = srv.handle({"cmd": "q", "q": [0.2] * 7, "dq": raw_dq})
        self.assertTrue(resp["ok"])
        expected_dq = [
            srv.FW_JF_VEL_MAX[0], -2.0, 0.0, 1.5,
            srv.FW_JF_VEL_MAX[4], 0.0, -0.5,
        ]
        # Arrival frame (plus stop background resend thread right away for deterministic ticks).
        srv._stop_stream()
        srv._stream_stop.clear()
        self.assertTrue(srv._arm.sent)
        for got, exp in zip(srv._arm.sent[0][3], expected_dq):
            self.assertAlmostEqual(got, exp, places=6)

        t0 = srv._last_cmd_t
        srv._arm.sent.clear()

        did_fresh, err_fresh = srv._stream_tick(t0 + srv.DQ_STALE_AGE - 0.005)
        self.assertTrue(did_fresh and err_fresh is None)
        for got, exp in zip(srv._arm.sent[-1][3], expected_dq):
            self.assertAlmostEqual(got, exp, places=6)

        did_decay, err_decay = srv._stream_tick(t0 + srv.DQ_STALE_AGE + srv.DQ_DECAY_TAU)
        self.assertTrue(did_decay and err_decay is None)
        scale_1tau = math.exp(-1.0)
        for got, exp in zip(srv._arm.sent[-1][3], expected_dq):
            self.assertAlmostEqual(got, exp * scale_1tau, places=5)

        did_zero, err_zero = srv._stream_tick(t0 + srv.DQ_STALE_AGE + 0.12)
        self.assertTrue(did_zero and err_zero is None)
        self.assertEqual(srv._arm.sent[-1][3], [0.0] * 7)

        srv.handle({"cmd": "hold"})
        srv._arm.sent.clear()
        did_hold, err_hold = srv._stream_tick(srv._last_cmd_t + 0.005)
        self.assertTrue(did_hold and err_hold is None)
        self.assertEqual(srv._arm.sent[-1][3], [0.0] * 7)


if __name__ == "__main__":
    unittest.main()
