#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Regression tests for STM32 graded servo gains, full-speed passthrough, and watchdog.

Pure Python standard library (runs in `scripts/ci.sh follow` without hardware or
third-party packages).
"""
import argparse
import ast
import math
from pathlib import Path
import subprocess
import sys
import threading
import time
import unittest
from unittest.mock import Mock

from measured_state import sdk_response

HERE = Path(__file__).resolve().parent


def _load_stm32_server_class(**deps):
    tree = ast.parse((HERE / "arm_follow_server_stm32.py").read_text(encoding="utf-8"))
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
        "math": math,
        "threading": threading,
        "time": time,
        "_to7": _to7,
        **deps,
    }
    exec(compile(ast.Module(body=[node], type_ignores=[]), "arm_follow_server_stm32.py", "exec"), ns)
    return ns["ArmFollowServer"]


def _load_arg_parser(cls):
    tree = ast.parse((HERE / "arm_follow_server_stm32.py").read_text(encoding="utf-8"))
    fn_node = next(
        n for n in tree.body
        if isinstance(n, ast.FunctionDef) and n.name == "build_arg_parser"
    )
    ns = {"argparse": argparse, "ArmFollowServer": cls}
    exec(compile(ast.Module(body=[fn_node], type_ignores=[]), "arm_follow_server_stm32.py", "exec"), ns)
    return ns["build_arg_parser"]()


def _make_fake_arm():
    arm = Mock()
    arm.n = 7
    arm.get_joint_limits.return_value = ([-2.9] * 7, [2.9] * 7)
    arm.get_state.return_value = {
        "seq": 1,
        "mode": 4,
        "mode_name": "MIT_ALL",
        "flags": [],
        "n": 7,
        "enabled": True,
        "joint_fault": 0,
        "joints": [(0.0, 0.0, 0.0, 30.0, 31.0, 0) for _ in range(7)],
    }
    arm.get_q.return_value = [0.0] * 7
    arm.enable.return_value = True
    arm.measured_state.return_value = {
        "ok": True,
        "cmd": "state",
        "request_id": 1,
        "valid": True,
        "q": [0.0] * 7,
        "age_s": 0.005,
    }
    return arm


def _count_reversals(samples, thresh=None) -> int:
    if thresh is None:
        thresh = math.radians(0.25)
    if not samples:
        return 0
    pivots = [samples[0]]
    reversals = 0
    direction = 0
    for val in samples[1:]:
        diff = val - pivots[-1]
        if direction == 0:
            if abs(diff) >= thresh:
                direction = 1 if diff > 0 else -1
                pivots.append(val)
        elif direction == 1:
            if val > pivots[-1]:
                pivots[-1] = val
            elif pivots[-1] - val >= thresh:
                direction = -1
                reversals += 1
                pivots.append(val)
        else:
            if val < pivots[-1]:
                pivots[-1] = val
            elif val - pivots[-1] >= thresh:
                direction = 1
                reversals += 1
                pivots.append(val)
    return reversals


def _simulate_firmware_limited_stop(kp: float, kd: float) -> dict:
    """Simulate J2 closed-loop settling under STM32 firmware 300 Hz slew_linear."""
    inertia = 0.85
    b_visc = 1.10
    tau_bias = 2.30
    fw_vmax = 6.283
    dt = 1.0 / 200.0
    sub_dt = 0.001
    fw_dt = 1.0 / 300.0
    stop_t = 0.45
    final_target = 1.20

    q_meas = 0.0
    dq_meas = 0.0
    fw_q_ref = 0.0
    fw_acc_time = 0.0
    post_stop_meas = []

    for step in range(1, 560):
        t_sim = step * dt
        q_sent = final_target * min(1.0, t_sim / stop_t)
        for _ in range(5):
            fw_acc_time += sub_dt
            while fw_acc_time >= fw_dt - 1e-9:
                fw_acc_time -= fw_dt
                max_step = fw_vmax * fw_dt
                fw_q_ref += max(-max_step, min(max_step, q_sent - fw_q_ref))
            tau_pd = kp * (fw_q_ref - q_meas) + kd * (0.0 - dq_meas)
            tau_pd = max(-97.0, min(97.0, tau_pd))
            ddq = (tau_pd - b_visc * dq_meas - tau_bias) / inertia
            dq_meas += ddq * sub_dt
            q_meas += dq_meas * sub_dt
            if t_sim > stop_t:
                post_stop_meas.append(q_meas)

    return {
        "reversals": _count_reversals(post_stop_meas),
        "meas_swing_deg": math.degrees(max(post_stop_meas) - min(post_stop_meas)),
        "final_error_deg": abs(math.degrees(q_meas - final_target)),
    }


class Stm32FollowGainsTests(unittest.TestCase):
    def test_default_gains_are_graded_by_motor_tier_and_within_mit_bounds(self):
        fake_arm = _make_fake_arm()
        cls = _load_stm32_server_class(Stm32Arm=lambda *a, **kw: fake_arm)
        server = cls("/dev/fake0", mode="jf")
        self.addCleanup(server._stop_stream)

        self.assertEqual(server._kp, [160.0, 180.0, 100.0, 90.0, 50.0, 50.0, 50.0])
        self.assertEqual(server._kd, [5.0, 5.0, 4.5, 4.0, 2.0, 2.0, 2.0])
        for kp_i, kd_i in zip(server._kp, server._kd):
            self.assertGreater(kp_i, 0.0)
            self.assertLessEqual(kp_i, cls.MIT_KP_MAX)
            self.assertGreater(kd_i, 0.0)
            self.assertLessEqual(kd_i, cls.MIT_KD_MAX)

        # 97 Nm shoulder joints > 27 Nm upper-arm/elbow joints > 12.5 Nm wrist joints
        self.assertGreater(min(server._kp[0], server._kp[1]), max(server._kp[2], server._kp[3]))
        self.assertGreater(min(server._kp[2], server._kp[3]), max(server._kp[4:]))
        self.assertGreater(min(server._kd[0], server._kd[1]), max(server._kd[2], server._kd[3]))
        self.assertGreater(min(server._kd[2], server._kd[3]), max(server._kd[4:]))

        self.assertTrue(server.handle({"cmd": "start"})["ok"])
        self.assertTrue(server.handle({"cmd": "q", "q": [0.05] * 7})["ok"])
        server._stop_stream()
        self.assertGreaterEqual(fake_arm.joint_follow_stream.call_count, 1)
        sent_q, sent_dq, sent_kp, sent_kd = fake_arm.joint_follow_stream.call_args[0]
        self.assertEqual(sent_q, [0.05] * 7)
        self.assertEqual(sent_dq, [0.0] * 7)
        self.assertEqual(sent_kp, list(cls.DEFAULT_KP))
        self.assertEqual(sent_kd, list(cls.DEFAULT_KD))

    def test_explicit_gains_and_invalid_values_are_validated(self):
        fake_arm = _make_fake_arm()
        cls = _load_stm32_server_class(Stm32Arm=lambda *a, **kw: fake_arm)
        custom_kp = [120, 140, 85, 75, 45, 45, 45]
        custom_kd = [3.5, 4.0, 3.0, 2.5, 1.8, 1.8, 1.8]
        server = cls("/dev/fake0", mode="jf", kp=custom_kp, kd=custom_kd)
        self.addCleanup(server._stop_stream)
        self.assertEqual(server._kp, [float(x) for x in custom_kp])
        self.assertEqual(server._kd, [float(x) for x in custom_kd])

        with self.assertRaises(ValueError):
            cls("/dev/fake0", mode="jf", kp=[-10, 50, 50, 50, 50, 50, 50])
        with self.assertRaises(ValueError):
            cls("/dev/fake0", mode="jf", kd=[2, 2, float("nan"), 2, 2, 2, 2])
        with self.assertRaises(ValueError):
            cls("/dev/fake0", mode="jf", stream_hz=0)

    def test_follow_yaml_and_cli_omit_removed_software_slew_knobs(self):
        out = subprocess.check_output(
            [sys.executable, "follow_config.py", "--print", "arm_stm32"],
            cwd=str(HERE),
            text=True,
        ).strip()
        self.assertNotIn("--kp", out)
        self.assertNotIn("--kd", out)
        self.assertNotIn("--max-speed", out)
        self.assertNotIn("--max-accel", out)
        self.assertNotIn("--no-slew-limit", out)
        self.assertNotIn("--slew-limit", out)
        self.assertIn("--stream-hz 200.0", out)

        import follow_config
        self.assertFalse(hasattr(follow_config, "NEGATED_FLAGS"))
        self.assertNotIn("max_speed", follow_config.load()["arm_stm32"])
        self.assertNotIn("max_accel", follow_config.load()["arm_stm32"])
        self.assertNotIn("no_slew_limit", follow_config.load()["arm_stm32"])

        cls = _load_stm32_server_class()
        parser = _load_arg_parser(cls)
        for removed in (["--no-slew-limit"], ["--slew-limit"], ["--max-speed", "1", "1", "1", "1", "1", "1", "1"],
                        ["--max-accel", "1", "1", "1", "1", "1", "1", "1"]):
            with self.assertRaises(SystemExit):
                parser.parse_args(removed)

    def test_graded_gains_improve_firmware_limited_stop_settling(self):
        legacy = _simulate_firmware_limited_stop(kp=50.0, kd=2.0)
        cls = _load_stm32_server_class(Stm32Arm=lambda *a, **kw: _make_fake_arm())
        upgraded = _simulate_firmware_limited_stop(kp=cls.DEFAULT_KP[1], kd=cls.DEFAULT_KD[1])

        self.assertLessEqual(upgraded["reversals"], legacy["reversals"])
        self.assertLess(upgraded["final_error_deg"], 0.85)
        self.assertLess(upgraded["final_error_deg"], legacy["final_error_deg"])

    def test_full_speed_passthrough_keeps_limits_hold_and_telemetry(self):
        from joint_stream import AsyncJointPublisher, STREAM_FOLLOW_COMMAND

        collected = []
        pub = AsyncJointPublisher(arm_id="armA", zenoh_enabled=False, on_sample=collected.append).start()
        fake_arm = _make_fake_arm()
        cls = _load_stm32_server_class(Stm32Arm=lambda *a, **kw: fake_arm)
        srv = cls("/dev/fake0", mode="jf", joint_publisher=pub, stream_hz=200.0)
        srv._ensure_stream_thread = lambda: None
        try:
            self.assertTrue(srv.handle({"cmd": "start"})["ok"])
            self.assertTrue(
                srv.handle({
                    "cmd": "q",
                    "q": [0.0, 1.5, 0.0, 0.95, 0.0, 0.0, 0.0],
                    "dq": [0.0, 2.0, 0.0, 1.5, 25.0, 0.0, 0.0],
                    "seq": 42,
                    "ts_mono_ns": 1234567890,
                })["ok"]
            )
            sent_q, sent_dq, _, _ = fake_arm.joint_follow_stream.call_args[0]
            self.assertEqual(sent_q[1], 1.5)
            # J4 upper limit (0.593412) is still clamped in full-speed mode.
            self.assertAlmostEqual(sent_q[3], 0.593412, places=6)
            self.assertEqual(sent_dq[1], 2.0)
            # Outward velocity into the clamped J4 upper limit is zeroed.
            self.assertEqual(sent_dq[3], 0.0)
            # J5 velocity is clamped to firmware FW_JF_VEL_MAX[4] (20.944 rad/s).
            self.assertEqual(sent_dq[4], srv.FW_JF_VEL_MAX[4])

            fake_arm.measured_state.return_value = {"valid": True, "q": [0.1] * 7}
            fake_arm.joint_follow_stream.reset_mock()
            self.assertTrue(srv.handle({"cmd": "hold"})["ok"])
            hold_q, hold_dq, _, _ = fake_arm.joint_follow_stream.call_args[0]
            self.assertEqual(hold_q, [0.1] * 7)
            self.assertEqual(hold_dq, [0.0] * 7)

            fake_arm.joint_follow_stream.reset_mock()
            srv._stream_tick(time.monotonic() + 0.005, resampled=False)
            keep_q, keep_dq, _, _ = fake_arm.joint_follow_stream.call_args[0]
            self.assertEqual(keep_q, [0.1] * 7)
            self.assertEqual(keep_dq, [0.0] * 7)

            did_idle, _ = srv._stream_tick(time.monotonic() + srv.STREAM_IDLE_TIMEOUT + 0.05, resampled=True)
            self.assertFalse(did_idle)
        finally:
            srv.request_shutdown()
            pub.close()

        arrivals = [
            r for r in collected
            if r["stream"] == STREAM_FOLLOW_COMMAND and r["valid"] and r.get("upstream_seq") == 42
            and not (r.get("meta") or {}).get("resampled")
        ]
        self.assertGreaterEqual(len(arrivals), 1)
        self.assertEqual((arrivals[0].get("meta") or {}).get("upstream_ts_mono_ns"), 1234567890)
        self.assertTrue((arrivals[0].get("meta") or {}).get("clamped"))
        self.assertEqual((arrivals[0].get("meta") or {}).get("dq")[1], 2.0)
        self.assertEqual((arrivals[0].get("meta") or {}).get("dq")[3], 0.0)
        self.assertEqual((arrivals[0].get("meta") or {}).get("dq")[4], 20.944)

    def test_true_mid_stroke_packet_drop_watchdog_and_recovery_without_stale_replay(self):
        class _FakeClock:
            def __init__(self):
                self.now = 100.0
            def monotonic(self):
                return self.now
            def time(self):
                return 1000.0 + self.now

        clock = _FakeClock()
        fake_arm = _make_fake_arm()
        dispatched = []
        measured_j2 = [0.0]

        fake_arm.joint_follow_stream.side_effect = lambda q7, dq7, kp7, kd7: dispatched.append(
            (clock.now, list(q7), list(dq7))
        )
        fake_arm.get_q.side_effect = lambda: [0.0, measured_j2[0], 0.0, 0.0, 0.0, 0.0, 0.0]

        cls = _load_stm32_server_class(Stm32Arm=lambda *a, **kw: fake_arm, time=clock)
        server = cls("/dev/fake0", mode="jf", stream_hz=200.0)
        server._ensure_stream_thread = lambda: None
        self.addCleanup(server._stop_stream)

        self.assertTrue(server.handle({"cmd": "start"})["ok"])

        dt = 1.0 / 200.0
        drop_t = 0.22
        v_sub = 2.5
        pre_drop_target = 0.0
        next_60 = 1.0 / 60.0
        arrival_count = 0
        watchdog_tripped_t = None
        dropout_dq_j2 = []

        for step in range(1, 140):
            clock.now = 100.0 + step * dt
            t_rel = step * dt
            if t_rel <= drop_t + 1e-9:
                if t_rel >= next_60 - 1e-9:
                    pre_drop_target = v_sub * next_60
                    next_60 += 1.0 / 60.0
                    arrival_count += 1
                    self.assertTrue(
                        server.handle({"cmd": "q", "q": [0.0, pre_drop_target, 0.0, 0.0, 0.0, 0.0, 0.0]})["ok"]
                    )
                    if arrival_count == 1:
                        self.assertEqual(dispatched[-1][2], [0.0] * 7)
                    else:
                        self.assertAlmostEqual(dispatched[-1][2][1], v_sub, delta=0.45)
            else:
                did_tick, _ = server._stream_tick(clock.now, resampled=True)
                if did_tick:
                    self.assertEqual(dispatched[-1][1][1], pre_drop_target)
                    dq_j2 = dispatched[-1][2][1]
                    self.assertGreaterEqual(dq_j2, 0.0)
                    self.assertLessEqual(dq_j2, v_sub + 0.45)
                    dropout_dq_j2.append(dq_j2)
                elif watchdog_tripped_t is None:
                    watchdog_tripped_t = t_rel

        self.assertGreater(len(dropout_dq_j2), 5)
        for prev_v, cur_v in zip(dropout_dq_j2, dropout_dq_j2[1:]):
            self.assertLessEqual(cur_v, prev_v + 1e-9)
        self.assertEqual(dropout_dq_j2[-1], 0.0)

        self.assertIsNotNone(watchdog_tripped_t)
        self.assertGreaterEqual(watchdog_tripped_t, drop_t + server.STREAM_IDLE_TIMEOUT - 1e-6)
        self.assertTrue(server._idle_timed_out)
        self.assertIsNone(server._command_target)

        # Recovery path A: repeated start (already=True) clears timeout and resets target to measured q.
        clock.now += 0.15
        measured_j2[0] = 0.42
        dispatched.clear()
        start_res = server.handle({"cmd": "start"})
        self.assertTrue(start_res["ok"])
        self.assertTrue(start_res.get("already"))
        self.assertEqual(server._q_cmd[1], 0.42)
        self.assertTrue(server.handle({"cmd": "q", "q": [0.0, 0.44, 0.0, 0.0, 0.0, 0.0, 0.0]})["ok"])
        self.assertEqual(dispatched[-1][1][1], 0.44)
        self.assertEqual(dispatched[-1][2], [0.0] * 7)

        # Force a second blackout timeout, then recover directly via a new q command without start.
        clock.now += 0.35
        did_after_gap, _ = server._stream_tick(clock.now, resampled=True)
        self.assertFalse(did_after_gap)
        self.assertTrue(server._idle_timed_out)

        clock.now += 0.12
        dispatched.clear()
        self.assertTrue(server.handle({"cmd": "q", "q": [0.0, 0.40, 0.0, 0.0, 0.0, 0.0, 0.0]})["ok"])
        self.assertEqual(dispatched[0][1][1], 0.40)
        self.assertEqual(dispatched[0][2], [0.0] * 7)

    def test_dq_feedforward_eliminates_steady_state_pd_velocity_lag(self):
        class _FakeClock:
            def __init__(self):
                self.now = 10.0
            def monotonic(self):
                return self.now
            def time(self):
                return 1000.0 + self.now

        def run_ramp(joint_idx: int, inertia: float, b_visc: float, tau_max: float,
                     use_server_ff: bool) -> tuple[float, float]:
            clock = _FakeClock()
            fake_arm = _make_fake_arm()
            q_init = -1.5 if joint_idx == 3 else 0.0
            fake_arm.get_q.return_value = [q_init if i == joint_idx else 0.0 for i in range(7)]
            latest_cmd = {"q": q_init, "dq": 0.0, "kp": 0.0, "kd": 0.0}

            def cap_jf(q7, dq7, kp7, kd7):
                latest_cmd["q"] = q7[joint_idx]
                latest_cmd["dq"] = dq7[joint_idx] if use_server_ff else 0.0
                latest_cmd["kp"] = kp7[joint_idx]
                latest_cmd["kd"] = kd7[joint_idx]

            fake_arm.joint_follow_stream.side_effect = cap_jf
            cls = _load_stm32_server_class(Stm32Arm=lambda *a, **kw: fake_arm, time=clock)
            srv = cls("/dev/fake0", mode="jf", stream_hz=200.0)
            srv._ensure_stream_thread = lambda: None
            srv.handle({"cmd": "start"})

            fw_dt = 1.0 / 300.0
            fw_vmax = srv.FW_JF_VEL_MAX[joint_idx]
            q_meas = q_init
            dq_meas = 0.0
            fw_q_ref = q_init
            v_cmd = 3.0
            t_ramp_end = 0.55
            next_up = 0.0
            next_200 = 0.0
            cruise_lags_ms = []
            stop_target = q_init + v_cmd * t_ramp_end
            post_stop = []

            for k in range(1, 360):
                t_rel = k * fw_dt
                clock.now = 10.0 + t_rel
                if t_rel >= next_up - 1e-9:
                    if t_rel <= t_ramp_end:
                        q_t = q_init + v_cmd * t_rel
                        dq_t = v_cmd
                    else:
                        q_t = stop_target
                        dq_t = 0.0
                    q_msg = [0.0] * 7
                    dq_msg = [0.0] * 7
                    q_msg[joint_idx] = q_t
                    dq_msg[joint_idx] = dq_t
                    srv.handle({"cmd": "q", "q": q_msg, "dq": dq_msg})
                    next_up += 1.0 / 60.0
                elif t_rel >= next_200 - 1e-9:
                    srv._stream_tick(clock.now, resampled=True)
                    next_200 += 1.0 / 200.0

                max_step = fw_vmax * fw_dt
                fw_q_ref += max(-max_step, min(max_step, latest_cmd["q"] - fw_q_ref))
                dq_s = max(-fw_vmax, min(fw_vmax, latest_cmd["dq"]))
                for _ in range(4):
                    sdt = fw_dt / 4.0
                    tau = latest_cmd["kp"] * (fw_q_ref - q_meas) + latest_cmd["kd"] * (dq_s - dq_meas)
                    tau = max(-tau_max, min(tau_max, tau))
                    dq_meas += ((tau - b_visc * dq_meas) / inertia) * sdt
                    q_meas += dq_meas * sdt

                if 0.25 <= t_rel <= 0.50:
                    cruise_lags_ms.append(((latest_cmd["q"] - q_meas) / v_cmd) * 1000.0)
                if t_rel >= t_ramp_end + 0.35:
                    post_stop.append(abs(q_meas - stop_target))

            srv.request_shutdown()
            return sum(cruise_lags_ms) / len(cruise_lags_ms), max(post_stop)

        # J4 (kp=90, kd=4.0 -> kd/kp = 44.4 ms) and J5 (kp=50, kd=2.0 -> kd/kp = 40.0 ms).
        for j_idx, inertia, b_visc, tau_max in ((3, 0.14, 0.10, 40.0), (4, 0.015, 0.02, 12.5)):
            lag_zero, _ = run_ramp(j_idx, inertia, b_visc, tau_max, use_server_ff=False)
            lag_ff, settle_err_ff = run_ramp(j_idx, inertia, b_visc, tau_max, use_server_ff=True)
            self.assertGreater(lag_zero, 38.0)
            self.assertLess(lag_ff, 10.0)
            self.assertLess(settle_err_ff, 0.03)

    def test_near_limit_dq_taper_prevents_overshoot_beyond_sync_measured_margin(self):
        fake_arm = _make_fake_arm()
        cls = _load_stm32_server_class(Stm32Arm=lambda *a, **kw: fake_arm)
        srv = cls("/dev/fake0", mode="jf", stream_hz=200.0)
        srv._ensure_stream_thread = lambda: None
        self.addCleanup(srv.request_shutdown)
        self.assertTrue(srv.handle({"cmd": "start"})["ok"])

        taper = srv.DQ_LIMIT_TAPER_RAD
        # Pre-clipped frame right at q_min[4] (clamped == []): outward dq must still be zeroed.
        q_at_min = [0.0] * 7
        q_at_min[4] = srv._q_min[4]
        dq_outward = [0.0] * 7
        dq_outward[4] = -5.3
        self.assertTrue(srv.handle({"cmd": "q", "q": q_at_min, "dq": dq_outward})["ok"])
        sent_dq = fake_arm.joint_follow_stream.call_args[0][1]
        self.assertEqual(sent_dq[4], 0.0)

        # Mid-taper outward dq is scaled linearly; J1 > FW_JF_VEL_MAX[0] is clamped before tapering.
        q_mid = [0.0] * 7
        q_mid[0] = srv._q_max[0] - 0.5 * taper
        q_mid[4] = srv._q_min[4] + 0.5 * taper
        dq_mid = [50.0, 0.0, 0.0, 0.0, -4.0, 0.0, 0.0]
        self.assertTrue(srv.handle({"cmd": "q", "q": q_mid, "dq": dq_mid})["ok"])
        sent_dq = fake_arm.joint_follow_stream.call_args[0][1]
        self.assertAlmostEqual(sent_dq[0], 0.5 * srv.FW_JF_VEL_MAX[0], places=6)
        self.assertAlmostEqual(sent_dq[4], -2.0, places=6)

        # Inward pullback dq directly from q_min[4] stays at 100%.
        dq_inward = [0.0] * 7
        dq_inward[4] = 4.0
        self.assertTrue(srv.handle({"cmd": "q", "q": q_at_min, "dq": dq_inward})["ok"])
        sent_dq = fake_arm.joint_follow_stream.call_args[0][1]
        self.assertAlmostEqual(sent_dq[4], 4.0, places=6)

        class _FakeClock:
            def __init__(self):
                self.now = 50.0

            def monotonic(self):
                return self.now

            def time(self):
                return 1000.0 + self.now

        def run_limit_slam(j_idx: int, kp: float, kd: float, tau_max: float, inertia: float,
                           fric_v: float, wall_stiff: float, wall_damp: float, wall_tmax: float,
                           q_max: float, use_server_taper: bool) -> float:
            clock = _FakeClock()
            arm = _make_fake_arm()
            q_init = q_max - 1.2
            arm.get_q.return_value = [q_init if i == j_idx else 0.0 for i in range(7)]
            latest = {"q": q_init, "dq": 0.0}

            def cap_jf(q7, dq7, kp7, kd7):
                latest["q"] = q7[j_idx]
                latest["dq"] = dq7[j_idx]

            arm.joint_follow_stream.side_effect = cap_jf
            s_cls = _load_stm32_server_class(Stm32Arm=lambda *a, **kw: arm, time=clock)
            s = s_cls("/dev/fake0", mode="jf", stream_hz=200.0)
            s._ensure_stream_thread = lambda: None
            s.handle({"cmd": "start"})

            fw_vmax = s.FW_JF_VEL_MAX[j_idx]
            q_cmd = q_init
            v_cmd = 0.0
            q_meas = q_init
            dq_meas = 0.0
            q_ref_fw = q_init
            dt_teleop = 1.0 / 60.0
            dt_fw = 1.0 / 300.0
            accel = 60.0
            max_q_meas = -1e9

            for step in range(120):
                clock.now = 50.0 + step * dt_teleop
                candidate = q_max
                step_fraction = min(1.0, (1.5 * dt_teleop) / max(abs((q_max + 0.8) - q_cmd) * 0.4, 1e-6))
                delta = candidate - q_cmd
                v_des = delta / dt_teleop
                remaining = abs(delta) / max(step_fraction, 1e-12)
                braking = math.sqrt((accel * dt_teleop) ** 2 + 2.0 * accel * remaining) - accel * dt_teleop
                cap = min(braking, 6.0)
                v_target = math.copysign(min(abs(v_des), cap), v_des) if abs(v_des) > 1e-12 else 0.0
                dv = max(-accel * dt_teleop, min(accel * dt_teleop, v_target - v_cmd))
                v_next = v_cmd + dv
                q_new = min(q_max, q_cmd + v_next * dt_teleop)
                v_cmd = (q_new - q_cmd) / dt_teleop
                q_cmd = q_new

                if use_server_taper:
                    q_msg = [0.0] * 7
                    dq_msg = [0.0] * 7
                    q_msg[j_idx] = q_cmd
                    dq_msg[j_idx] = v_cmd
                    s.handle({"cmd": "q", "q": q_msg, "dq": dq_msg})
                else:
                    latest["q"] = q_cmd
                    latest["dq"] = max(-fw_vmax, min(fw_vmax, v_cmd))

                for _ in range(5):
                    max_step = fw_vmax * dt_fw
                    diff_fw = latest["q"] - q_ref_fw
                    q_ref_fw = (q_ref_fw + math.copysign(max_step, diff_fw)) if abs(diff_fw) > max_step else latest["q"]
                    pen = q_meas - (q_max - 0.02)
                    wall = 0.0
                    if pen > 0.0:
                        wall = max(-wall_tmax, min(0.0, -wall_stiff * pen - (wall_damp * dq_meas if dq_meas > 0.0 else 0.0)))
                    tau = kp * (q_ref_fw - q_meas) + kd * (latest["dq"] - dq_meas) + wall - fric_v * dq_meas
                    tau = max(-tau_max, min(tau_max, tau))
                    dq_meas += (tau / inertia) * dt_fw
                    q_meas += dq_meas * dt_fw
                    max_q_meas = max(max_q_meas, q_meas)

            s.request_shutdown()
            return max_q_meas - q_max

        # Proximal high-inertia J3 and wrist J5 approaching q_max at 6.0 rad/s.
        cases = (
            (2, 100.0, 4.5, 40.0, 0.085, 0.20, 150.0, 2.0, 5.25, 2.80998),
            (4, 50.0, 2.0, 12.5, 0.012, 0.03, 100.0, 2.0, 1.0, 2.80998),
        )
        for params in cases:
            ov_untapered = run_limit_slam(*params, use_server_taper=False)
            ov_tapered = run_limit_slam(*params, use_server_taper=True)
            self.assertGreater(ov_untapered, 0.02)
            self.assertLess(ov_tapered, 0.01)


if __name__ == "__main__":
    unittest.main()
