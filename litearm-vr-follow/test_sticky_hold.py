"""Regression tests for STM32 target filtering without an attached arm."""
import math
import sys
import unittest
from pathlib import Path
from unittest.mock import MagicMock, patch

FOLLOW = Path(__file__).resolve().parent
with patch.object(sys, "path", [str(FOLLOW), *sys.path]), patch.dict(
    sys.modules, {"litearm": MagicMock(), "litearm.errors": MagicMock()}
):
    from arm_follow_server_stm32 import ArmFollowServer


class StickyHoldTest(unittest.TestCase):
    def make_server(self):
        server = ArmFollowServer.__new__(ArmFollowServer)
        server._max_speed = [2.0] * 7
        server._max_accel = [6.0] * 7
        server._reset_slew([0.0] * 7)
        return server

    def test_stable_target_preserves_slew_while_catching_up(self):
        server = self.make_server()
        reference = self.make_server()
        for frame in range(1, 91):
            angle = min(frame, 12) * 0.025
            target = [angle, -angle] + [0.0] * 5
            actual = server._slew_target(server._sticky_hold(target), 1 / 60)
            expected = reference._slew_target(target, 1 / 60)
            self.assertEqual(actual, expected, f"frame {frame}")
            self.assertEqual(server._dq_cmd, reference._dq_cmd)
        self.assertEqual(actual, target)
        self.assertEqual(server._dq_cmd, [0.0] * 7)

    def test_rest_noise_is_filtered_and_new_motion_releases_anchor(self):
        server = self.make_server()
        for _ in range(server.HOLD_FRAMES + 5):
            target = server._sticky_hold([server.REST_EPS / 2] * 7)
            server._slew_target(target, 1 / 60)
        self.assertEqual(server._q_cmd, [0.0] * 7)
        self.assertEqual(server._dq_cmd, [0.0] * 7)
        new_target = [2 * server.BREAK_EPS] * 7
        self.assertEqual(server._sticky_hold(new_target), new_target)

    def test_smooth_ramps_do_not_alternate_between_braking_and_acceleration(self):
        server = self.make_server()
        rates = [0.03, -0.12, 0.25, -0.5, 1.0, -1.5, 0.0]
        dt = 1 / 60
        for frame in range(1, 151):
            target = [round(rate * frame * dt, 6) for rate in rates]
            previous = server._q_cmd.copy()
            q = server._slew_target(server._sticky_hold(target), dt)
            if frame > 120:
                for i, rate in enumerate(rates):
                    self.assertAlmostEqual((q[i] - previous[i]) / dt, rate, delta=1e-4)
                    self.assertAlmostEqual(server._dq_cmd[i], rate, delta=1e-4)

    def test_reversal_and_irregular_frames_keep_velocity_consistent(self):
        server = self.make_server()
        server._max_speed = [0.8] * 7
        now = 0.0
        for frame in range(450):
            dt = (1 / 60, 1 / 90, 1 / 30, 0.05, 0.005)[frame % 5]
            now += dt
            angle = 0.25 * math.sin(math.pi * now) if frame < 360 else 0.0
            target = [angle, -angle] + [0.0] * 5
            before = server._q_cmd.copy()
            velocity = server._dq_cmd.copy()
            q = server._slew_target(server._sticky_hold(target), dt)
            for i, v in enumerate(server._dq_cmd):
                self.assertAlmostEqual(q[i] - before[i], v * dt, places=12)
                self.assertLessEqual(abs(v), server._max_speed[i] + 1e-12)
                self.assertLessEqual(abs(v - velocity[i]), server._max_accel[i] * dt + 1e-12)
                self.assertLessEqual(abs(q[i]), 0.25 + 1e-12)
        self.assertEqual(q, [0.0] * 7)
        self.assertEqual(server._dq_cmd, [0.0] * 7)

    def test_step_brakes_before_limit_and_holds_without_overshoot(self):
        server = self.make_server()
        target = [0.9, -0.9] + [0.0] * 5
        for frame in range(120):
            dt = (1 / 60, 0.05, 0.005)[frame % 3]
            previous = server._q_cmd.copy()
            q = server._slew_target(server._sticky_hold(target), dt)
            self.assertLessEqual(previous[0], q[0])
            self.assertLessEqual(q[0], target[0])
            self.assertEqual(q[0], -q[1])
        self.assertEqual(q, target)
        self.assertEqual(server._dq_cmd, [0.0] * 7)
