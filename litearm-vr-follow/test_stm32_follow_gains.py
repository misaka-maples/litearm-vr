#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Regression tests for STM32 graded servo gains and abrupt high-speed stop settling.

Pure Python standard library (runs in `scripts/ci.sh follow` without hardware or
third-party packages).
"""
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


def _simulate_abrupt_stop(kp: float, kd: float) -> dict:
    """Simulate J2 closed-loop response to a 2.0 rad/s motion and abrupt VR stop.

    Plant parameters match the system identification on PR #44 real-arm trace
    (`armA`, J2 shoulder pitch):
      - Effective reflected + link inertia I_eff = 0.85 kg*m^2
      - Residual gravity/static-friction torque bias tau_bias = 2.30 N*m
      - Upstream controller moves at 2.0 rad/s for 0.6 s (~68.8 deg), then
        stops abruptly and holds position while follow slew (`vmax=2.0 rad/s`,
        `amax=6.0 rad/s^2`) and 1 kHz firmware PD loop (`tau = kp*(q_cmd-q) +
        kd*(dq_cmd-dq)`) bring the joint to rest.
    """
    cls = _load_stm32_server_class(Stm32Arm=lambda *a, **kw: _make_fake_arm())
    planner = cls.__new__(cls)
    planner._max_speed = [2.0] * 7
    planner._max_accel = [6.0] * 7
    planner._reset_slew([0.0] * 7)

    inertia = 0.85
    tau_bias = 2.30
    ctrl_dt = 1.0 / 60.0
    substeps = 20
    sub_dt = ctrl_dt / substeps
    move_steps = 36   # 0.60 s at 2.0 rad/s -> target = 1.20 rad
    settle_steps = 150  # 2.50 s post-stop window
    final_target = 2.0 * move_steps * ctrl_dt

    q_meas = 0.0
    dq_meas = 0.0
    cmd_history = []
    post_cmd_stop_meas = []
    cmd_settled = False

    for step in range(1, move_steps + settle_steps + 1):
        raw_q = 2.0 * min(step, move_steps) * ctrl_dt
        target7 = planner._sticky_hold([0.0, raw_q, 0.0, 0.0, 0.0, 0.0, 0.0])
        cmd7 = planner._slew_target(target7, ctrl_dt)
        q_cmd = cmd7[1]
        dq_cmd = planner._dq_cmd[1]
        cmd_history.append(q_cmd)

        if step > move_steps and abs(q_cmd - final_target) < 1e-4 and abs(dq_cmd) < 1e-3:
            cmd_settled = True

        for _ in range(substeps):
            tau_pd = kp * (q_cmd - q_meas) + kd * (dq_cmd - dq_meas)
            ddq = (tau_pd - tau_bias) / inertia
            dq_meas += ddq * sub_dt
            q_meas += dq_meas * sub_dt
            if cmd_settled:
                post_cmd_stop_meas.append(q_meas)

    # Count direction reversals >= 0.25 deg after follow_command itself has stopped.
    thresh = math.radians(0.25)
    pivots = [post_cmd_stop_meas[0]]
    reversals = 0
    direction = 0
    for val in post_cmd_stop_meas[1:]:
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

    cmd_overshoot_deg = math.degrees(max(0.0, max(cmd_history) - final_target))
    meas_overshoot_deg = math.degrees(max(0.0, max(post_cmd_stop_meas) - final_target))
    meas_swing_deg = math.degrees(max(post_cmd_stop_meas) - min(post_cmd_stop_meas))
    final_error_deg = abs(math.degrees(q_meas - final_target))
    return {
        "cmd_overshoot_deg": cmd_overshoot_deg,
        "meas_overshoot_deg": meas_overshoot_deg,
        "meas_swing_deg": meas_swing_deg,
        "reversals": reversals,
        "final_error_deg": final_error_deg,
    }


class Stm32FollowGainsTests(unittest.TestCase):
    def test_default_gains_are_graded_by_motor_tier_and_within_mit_bounds(self):
        fake_arm = _make_fake_arm()
        cls = _load_stm32_server_class(Stm32Arm=lambda *a, **kw: fake_arm)
        server = cls("/dev/fake0", mode="jf")
        self.addCleanup(server._stop_stream)

        self.assertEqual(server._kp, [160.0, 180.0, 100.0, 90.0, 50.0, 50.0, 50.0])
        self.assertEqual(server._kd, [5.0, 5.0, 4.5, 4.0, 2.0, 2.0, 2.0])
        self.assertEqual(server._max_speed, [3.8, 3.8, 4.6, 5.2, 6.0, 6.0, 6.0])
        self.assertEqual(server._max_accel, [36.0, 36.0, 48.0, 52.0, 64.0, 64.0, 64.0])
        for kp_i, kd_i in zip(server._kp, server._kd):
            self.assertGreater(kp_i, 0.0)
            self.assertLessEqual(kp_i, cls.MIT_KP_MAX)
            self.assertGreater(kd_i, 0.0)
            self.assertLessEqual(kd_i, cls.MIT_KD_MAX)

        # 97 Nm shoulder joints >= 27 Nm upper-arm/elbow joints > 12.5 Nm wrist joints
        self.assertGreater(min(server._kp[0], server._kp[1]), max(server._kp[2], server._kp[3]))
        self.assertGreater(min(server._kp[2], server._kp[3]), max(server._kp[4:]))
        self.assertGreater(min(server._kd[0], server._kd[1]), max(server._kd[2], server._kd[3]))
        self.assertGreater(min(server._kd[2], server._kd[3]), max(server._kd[4:]))
        # Speed and acceleration bounds scale inversely with link inertia (shoulder < elbow < wrist)
        self.assertLess(max(server._max_speed[0], server._max_speed[1]), min(server._max_speed[2], server._max_speed[3]))
        self.assertLess(max(server._max_speed[2], server._max_speed[3]), min(server._max_speed[4:]))
        self.assertLess(max(server._max_accel[0], server._max_accel[1]), min(server._max_accel[2], server._max_accel[3]))
        self.assertLess(max(server._max_accel[2], server._max_accel[3]), min(server._max_accel[4:]))

        # Dispatched jf frames carry the graded defaults unless overridden.
        self.assertTrue(server.handle({"cmd": "start"})["ok"])
        self.assertTrue(server.handle({"cmd": "q", "q": [0.05] * 7})["ok"])
        server._stop_stream()
        self.assertGreaterEqual(fake_arm.joint_follow_stream.call_count, 1)
        _, _, sent_kp, sent_kd = fake_arm.joint_follow_stream.call_args[0]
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
            cls("/dev/fake0", mode="jf", max_speed=[0, 2, 2, 2, 2, 2, 2])
        with self.assertRaises(ValueError):
            cls("/dev/fake0", mode="jf", max_accel=[-1, 6, 6, 6, 6, 6, 6])
        with self.assertRaises(ValueError):
            cls("/dev/fake0", mode="jf", stream_hz=0)

    def test_follow_yaml_leaves_kp_kd_unset_and_forwards_graded_slew_and_stream_hz(self):
        out = subprocess.check_output(
            [sys.executable, "follow_config.py", "--print", "arm_stm32"],
            cwd=str(HERE),
            text=True,
        ).strip()
        self.assertNotIn("--kp", out)
        self.assertNotIn("--kd", out)
        self.assertIn("--max-speed 3.8 3.8 4.6 5.2 6.0 6.0 6.0", out)
        self.assertIn("--max-accel 36.0 36.0 48.0 52.0 64.0 64.0 64.0", out)
        self.assertIn("--stream-hz 200.0", out)

    def test_graded_gains_suppress_abrupt_high_speed_stop_oscillation(self):
        legacy = _simulate_abrupt_stop(kp=50.0, kd=2.0)
        cls = _load_stm32_server_class(Stm32Arm=lambda *a, **kw: _make_fake_arm())
        upgraded = _simulate_abrupt_stop(kp=cls.DEFAULT_KP[1], kd=cls.DEFAULT_KD[1])

        # The follow slew planner itself never overshoots the stop target.
        self.assertEqual(legacy["cmd_overshoot_deg"], 0.0)
        self.assertEqual(upgraded["cmd_overshoot_deg"], 0.0)

        # Legacy 50/2 rings multiple times and leaves >2.5 deg hang-off under load.
        self.assertGreaterEqual(legacy["reversals"], 3)
        self.assertGreater(legacy["final_error_deg"], 2.5)

        # Upgraded proximal gains cut post-stop swing and steady-state error sharply.
        self.assertLess(upgraded["reversals"], legacy["reversals"])
        self.assertLess(upgraded["meas_swing_deg"], legacy["meas_swing_deg"] * 0.45)
        self.assertLess(upgraded["final_error_deg"], 0.85)

    def _run_jf_200hz_abrupt_stop(
        self,
        *,
        j4_rad: float = -0.26,
        inertia_scale: float = 1.0,
        fb_advances: bool = True,
        cross_impulse_nm: float = 0.0,
        legacy_unshaped: bool = False,
    ) -> dict:
        fake_arm = _make_fake_arm()
        dispatched = []
        fb_state = {"seq": 1, "ts": 10.0, "q": [0.0, 0.0, 0.0, j4_rad, 0.0, 0.0, 0.0]}

        def capture_jf(q7, dq7, kp7, kd7):
            dispatched.append((list(q7), list(dq7), list(kp7), list(kd7)))

        fake_arm.joint_follow_stream.side_effect = capture_jf
        fake_arm.read_feedback_frame.side_effect = lambda: (
            fb_state["seq"], fb_state["ts"], list(fb_state["q"]), 7, 0, None
        )

        cls = _load_stm32_server_class(Stm32Arm=lambda *a, **kw: fake_arm)
        kd_override = [4.0, 4.5, 3.5, 3.0, 2.0, 2.0, 2.0] if legacy_unshaped else None
        server = cls("/dev/fake0", mode="jf", kd=kd_override, stream_hz=200.0)
        self.addCleanup(server._stop_stream)
        server._following = True
        server._holding = False
        server._reset_slew([0.0, 0.0, 0.0, j4_rad, 0.0, 0.0, 0.0])
        if legacy_unshaped:
            server._flare_tau = [0.0] * 7

        # Identified J2 shoulder-pitch plant from issue #58 telemetry (`133540.zip`).
        ext_true = max(0.0, min(1.0, (j4_rad + 2.1) / 2.1))
        inertia = (0.564 + 0.316 * ext_true) * inertia_scale
        b_visc = 1.10
        tau_bias = 1.50

        dt = 1.0 / 200.0
        substeps = 5
        sub_dt = dt / substeps
        move_steps = 90      # 0.45 s at 3.2 rad/s -> 1.44 rad (82.5 deg) then abrupt stop
        total_steps = 490    # 2.45 s total
        final_tgt = 3.2 * move_steps * dt

        q_meas = 0.0
        dq_meas = 0.0
        q_hist = [0.0] * 15  # 10 ms feedback transport delay
        t_base = time.monotonic()
        cmd_history = []
        post_stop_meas = []
        cmd_settled = False

        for step in range(1, total_steps + 1):
            t_sim = t_base + step * dt
            raw_j2 = 3.2 * min(step, move_steps) * dt
            server._last_cmd_t = t_sim
            server._command_target = [0.0, raw_j2, 0.0, j4_rad, 0.0, 0.0, 0.0]

            if fb_advances and step % 2 == 0:
                fb_state["seq"] += 1
                fb_state["ts"] = t_sim - 0.01
                fb_state["q"][1] = q_hist[-10]
            elif not fb_advances:
                fb_state["ts"] = t_sim

            dispatched.clear()
            if legacy_unshaped:
                q7 = server._slew_target(server._command_target, dt)
                dq7 = list(server._dq_cmd)
                q_sent, dq_sent, kp_s, kd_s = q7[1], dq7[1], server._kp[1], server._kd[1]
            else:
                server._stream_tick(t_sim, resampled=False)
                q7, dq7, kp7, kd7 = dispatched[-1]
                q_sent, dq_sent, kp_s, kd_s = q7[1], dq7[1], kp7[1], kd7[1]

            cmd_history.append(q_sent)
            if step > move_steps and abs(q_sent - final_tgt) < 1e-3 and abs(server._dq_cmd[1]) < 5e-3:
                cmd_settled = True

            for sub in range(substeps):
                t_sub = (step - 1) * dt + (sub + 1) * sub_dt
                t_stop = move_steps * dt
                tau_ext = cross_impulse_nm if (t_stop <= t_sub <= t_stop + 0.12) else 0.0
                tau_pd = kp_s * (q_sent - q_meas) + kd_s * (dq_sent - dq_meas)
                tau_pd = max(-97.0, min(97.0, tau_pd))
                ddq = (tau_pd - b_visc * dq_meas - tau_bias + tau_ext) / inertia
                dq_meas += ddq * sub_dt
                q_meas += dq_meas * sub_dt
                q_hist.append(q_meas)
                if len(q_hist) > 20:
                    q_hist.pop(0)
                if cmd_settled:
                    post_stop_meas.append(q_meas)

        thresh = math.radians(0.25)
        pivots = [post_stop_meas[0]]
        reversals = 0
        direction = 0
        for val in post_stop_meas[1:]:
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

        return {
            "cmd_overshoot_deg": math.degrees(max(0.0, max(cmd_history) - final_tgt)),
            "meas_overshoot_deg": math.degrees(max(0.0, max(post_stop_meas) - final_tgt)),
            "meas_swing_deg": math.degrees(max(post_stop_meas) - min(post_stop_meas)),
            "reversals": reversals,
            "fb_verified": bool(server._fb_verified),
            "server": server,
            "fake_arm": fake_arm,
        }

    def test_jf_200hz_flare_and_feedforward_eliminate_high_speed_stop_ringing(self):
        # Unshaped trapezoidal deceleration + Damiao kd=4.5 rings multiple times at 3.2 rad/s.
        baseline = self._run_jf_200hz_abrupt_stop(j4_rad=-0.26, legacy_unshaped=True)
        self.assertEqual(baseline["cmd_overshoot_deg"], 0.0)
        self.assertGreaterEqual(baseline["reversals"], 3)
        self.assertGreater(baseline["meas_overshoot_deg"], 2.0)

        # Upgraded jf control law settles cleanly at both extended and flexed elbow configs.
        extended = self._run_jf_200hz_abrupt_stop(j4_rad=-0.26, fb_advances=True)
        flexed = self._run_jf_200hz_abrupt_stop(j4_rad=-2.27, fb_advances=True)
        coupled = self._run_jf_200hz_abrupt_stop(
            j4_rad=-0.26, inertia_scale=1.35, cross_impulse_nm=8.0, fb_advances=True
        )
        stale_fb = self._run_jf_200hz_abrupt_stop(j4_rad=-0.26, fb_advances=False)

        for label, res, max_over in (
            ("extended", extended, 0.35),
            ("flexed", flexed, 0.35),
            ("coupled+mismatch", coupled, 0.50),
            ("stale_fb", stale_fb, 0.50),
        ):
            with self.subTest(case=label):
                self.assertEqual(res["cmd_overshoot_deg"], 0.0)
                self.assertEqual(res["reversals"], 0)
                self.assertLess(res["meas_overshoot_deg"], max_over)

        self.assertLess(extended["meas_swing_deg"], 0.35)
        self.assertTrue(extended["fb_verified"])
        self.assertFalse(stale_fb["fb_verified"])

        # hold command and holding keepalive ticks must always emit zero dq.
        srv = extended["server"]
        arm = extended["fake_arm"]
        arm.measured_state.return_value = {"valid": True, "q": [0.1] * 7}
        arm.joint_follow_stream.reset_mock()
        self.assertTrue(srv.handle({"cmd": "hold"})["ok"])
        _, sent_dq, _, _ = arm.joint_follow_stream.call_args[0]
        self.assertEqual(sent_dq, [0.0] * 7)
        arm.joint_follow_stream.reset_mock()
        srv._stream_tick(time.monotonic() + 0.005, resampled=False)
        _, keepalive_dq, _, _ = arm.joint_follow_stream.call_args[0]
        self.assertEqual(keepalive_dq, [0.0] * 7)

    def _run_sub_limit_60hz_to_200hz_sweep(self, *, pre60_baseline: bool = False, drop_mid_stroke: bool = False) -> dict:
        fake_arm = _make_fake_arm()
        dispatched = []
        j4_rad = -0.26
        fb_state = {"seq": 1, "ts": 10.0, "q": [0.0, 0.0, 0.0, j4_rad, 0.0, 0.0, 0.0]}

        def capture_jf(q7, dq7, kp7, kd7):
            dispatched.append((list(q7), list(dq7), list(kp7), list(kd7)))

        fake_arm.joint_follow_stream.side_effect = capture_jf
        fake_arm.read_feedback_frame.side_effect = lambda: (
            fb_state["seq"], fb_state["ts"], list(fb_state["q"]), 7, 0, None
        )

        cls = _load_stm32_server_class(Stm32Arm=lambda *a, **kw: fake_arm)
        if pre60_baseline:
            server = cls(
                "/dev/fake0",
                mode="jf",
                kd=[4.0, 4.5, 3.5, 3.0, 2.0, 2.0, 2.0],
                max_speed=[3.2, 3.2, 3.8, 3.8, 4.8, 4.8, 4.8],
                max_accel=[12.0, 12.0, 16.0, 16.0, 24.0, 24.0, 24.0],
                stream_hz=200.0,
            )
            server._flare_tau = [0.055, 0.065, 0.045, 0.040, 0.020, 0.020, 0.020]
        else:
            server = cls("/dev/fake0", mode="jf", stream_hz=200.0)
        self.addCleanup(server._stop_stream)
        server._following = True
        server._holding = False
        server._reset_slew([0.0, 0.0, 0.0, j4_rad, 0.0, 0.0, 0.0])

        # Identified extended-elbow J2 plant (`I_eff = 0.84 kg*m^2`, `B_visc = 1.10 N*m*s/rad`)
        ext_true = max(0.0, min(1.0, (j4_rad + 2.1) / 2.1))
        inertia = 0.564 + 0.316 * ext_true
        b_visc = 1.10

        dt = 1.0 / 200.0
        sub_dt = dt / 5.0
        v_sub = 2.5         # strictly below both old (3.2) and new (3.8) shoulder max_speed!
        stop_t = 0.45       # 1.125 rad sweep then abrupt stop or packet drop
        next_60 = 1.0 / 60.0
        last_q = 0.0

        q_meas = 0.0
        dq_meas = 0.0
        q_hist = [0.0] * 15
        t_base = time.monotonic()
        sent_q_hist = []
        post_stop_meas = []
        cruise_lag_deg = 0.0

        for step in range(1, 300):
            t_sim = step * dt
            t_mono = t_base + t_sim
            if (not drop_mid_stroke) or (t_sim <= stop_t + 1e-9):
                while t_sim >= next_60 - 1e-9:
                    last_q = v_sub * min(next_60, stop_t)
                    next_60 += 1.0 / 60.0
            server._last_cmd_t = t_mono
            server._command_target = [0.0, last_q, 0.0, j4_rad, 0.0, 0.0, 0.0]

            if step % 2 == 0:
                fb_state["seq"] += 1
                fb_state["ts"] = t_mono - 0.01
                fb_state["q"][1] = q_hist[-10]

            dispatched.clear()
            if pre60_baseline:
                q7 = server._slew_target(server._command_target, dt)
                dq7 = list(server._dq_cmd)
                q_sent, dq_sent, kp_s, kd_s = q7[1], dq7[1], server._kp[1], server._kd[1]
            else:
                server._stream_tick(t_mono, resampled=False)
                q7, dq7, kp7, kd7 = dispatched[-1]
                q_sent, dq_sent, kp_s, kd_s = q7[1], dq7[1], kp7[1], kd7[1]

            sent_q_hist.append(q_sent)
            for _ in range(5):
                tau = max(-97.0, min(97.0, kp_s * (q_sent - q_meas) + kd_s * (dq_sent - dq_meas)))
                dq_meas += ((tau - b_visc * dq_meas) / inertia) * sub_dt
                q_meas += dq_meas * sub_dt
                q_hist.append(q_meas)
                if len(q_hist) > 20:
                    q_hist.pop(0)
                if t_sim > stop_t:
                    post_stop_meas.append(q_meas)
            if abs(t_sim - 0.40) < 1e-6:
                cruise_lag_deg = math.degrees(v_sub * t_sim - q_meas)

        thresh = math.radians(0.25)
        pivots = [post_stop_meas[0]]
        reversals = 0
        direction = 0
        for val in post_stop_meas[1:]:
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

        ref_final = v_sub * stop_t if not drop_mid_stroke else last_q
        return {
            "cruise_lag_deg": cruise_lag_deg,
            "cmd_max_deg_over": math.degrees(max(0.0, max(sent_q_hist) - ref_final)),
            "meas_overshoot_deg": math.degrees(max(0.0, max(post_stop_meas) - ref_final)),
            "reversals": reversals,
        }

    def test_sub_limit_high_speed_lag_reduced_and_packet_drop_never_overshoots(self):
        baseline = self._run_sub_limit_60hz_to_200hz_sweep(pre60_baseline=True)
        abrupt_stop = self._run_sub_limit_60hz_to_200hz_sweep(pre60_baseline=False, drop_mid_stroke=False)
        packet_drop = self._run_sub_limit_60hz_to_200hz_sweep(pre60_baseline=False, drop_mid_stroke=True)

        self.assertGreater(baseline["cruise_lag_deg"], 14.0)
        self.assertLess(abrupt_stop["cruise_lag_deg"], 8.0)
        self.assertLess(abrupt_stop["cruise_lag_deg"], baseline["cruise_lag_deg"] * 0.55)
        for label, res in (("abrupt_stop", abrupt_stop), ("packet_drop", packet_drop)):
            with self.subTest(case=label):
                self.assertLessEqual(res["cmd_max_deg_over"], 1e-6)
                self.assertLess(res["meas_overshoot_deg"], 0.25)
                self.assertEqual(res["reversals"], 0)

        # Arrival follow_command telemetry records must forward upstream_ts_mono_ns.
        from joint_stream import AsyncJointPublisher, STREAM_FOLLOW_COMMAND

        collected = []
        pub = AsyncJointPublisher(arm_id="armA", zenoh_enabled=False, on_sample=collected.append).start()
        fake_arm = _make_fake_arm()
        cls = _load_stm32_server_class(Stm32Arm=lambda *a, **kw: fake_arm)
        srv = cls("/dev/fake0", mode="jf", joint_publisher=pub, stream_hz=200.0)
        try:
            self.assertTrue(srv.handle({"cmd": "start"})["ok"])
            self.assertTrue(srv.handle({"cmd": "q", "q": [0.05] * 7, "seq": 42, "ts_mono_ns": 1234567890})["ok"])
            srv._stop_stream()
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


if __name__ == "__main__":
    unittest.main()
