"""Regression tests for STM32 sticky rest filtering and joint-limit clamping."""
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
        server._q_min = [-2.9] * 7
        server._q_max = [2.9] * 7
        server._reset_target([0.0] * 7)
        return server

    def test_rest_noise_freezes_to_anchor_and_motion_releases_without_lag(self):
        server = self.make_server()
        for _ in range(server.HOLD_FRAMES + 5):
            filtered = server._sticky_hold([server.REST_EPS / 2] * 7)
        self.assertEqual(filtered, [0.0] * 7)

        new_target = [2 * server.BREAK_EPS] * 7
        self.assertEqual(server._sticky_hold(new_target), new_target)
        # Subsequent motion passes straight through with zero software slew delay.
        fast_target = [1.2, -1.5, 0.8, -0.4, 0.6, -0.3, 0.9]
        self.assertEqual(server._sticky_hold(fast_target), fast_target)

    def test_intermediate_band_passes_through_without_double_deadband(self):
        server = self.make_server()
        mid = (server.REST_EPS + server.BREAK_EPS) * 0.5
        target = [mid, -mid] + [0.0] * 5
        for _ in range(server.HOLD_FRAMES + 2):
            self.assertEqual(server._sticky_hold(target), target)

    def test_joint_limits_clamp_out_of_range_targets(self):
        server = self.make_server()
        server._q_min = [-1.0, -1.5, -2.0, -2.5, -1.0, -1.0, -1.0]
        server._q_max = [1.0, 1.5, 2.0, 0.5, 1.0, 1.0, 1.0]
        raw = [1.8, -2.0, 0.3, 0.9, -1.2, 0.0, 1.0]
        out, clamped = server._clamp_to_joint_limits(raw)
        self.assertEqual(out, [1.0, -1.5, 0.3, 0.5, -1.0, 0.0, 1.0])
        self.assertEqual([idx for idx, _orig, _new in clamped], [0, 1, 3, 4])


if __name__ == "__main__":
    unittest.main()
