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
        self.assertEqual(server._kd, [4.0, 4.5, 3.5, 3.0, 2.0, 2.0, 2.0])
        self.assertEqual(server._max_speed, [3.2, 3.2, 3.8, 3.8, 4.8, 4.8, 4.8])
        self.assertEqual(server._max_accel, [12.0, 12.0, 16.0, 16.0, 24.0, 24.0, 24.0])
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
        self.assertIn("--max-speed 3.2 3.2 3.8 3.8 4.8 4.8 4.8", out)
        self.assertIn("--max-accel 12.0 12.0 16.0 16.0 24.0 24.0 24.0", out)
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


if __name__ == "__main__":
    unittest.main()
