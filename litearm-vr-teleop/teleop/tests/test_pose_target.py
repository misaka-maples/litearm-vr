"""Regression tests for motion lost to per-frame deadbands and IK progress."""
import unittest
from types import SimpleNamespace

import numpy as np
from scipy.spatial.transform import Rotation as R
from litearm_teleop.pose_target import AnchoredPoseTarget


class PoseTargetTests(unittest.TestCase):
    def make(self, alpha=1., deadband=True, frame="tool", mapping=None, signs=None):
        tuning = SimpleNamespace(smooth_alpha=alpha, deadband_t_in=.0002,
                                 deadband_t_out=.001, deadband_r_in=.002,
                                 deadband_r_out=.01)
        if not deadband:
            tuning.deadband_t_in = tuning.deadband_t_out = 0.
            tuning.deadband_r_in = tuning.deadband_r_out = 0.
        obj = AnchoredPoseTarget(tuning, np.eye(3) if mapping is None else mapping,
                                 np.eye(3), np.ones(3) if signs is None else signs, frame)
        obj.start(np.zeros(3), [0, 0, 0, 1], np.zeros(3), np.eye(3), 0.)
        return obj

    def test_slow_motion_accumulates(self):
        obj = self.make()
        for i in range(1, 301):
            obj.update([i*.0001, 0, 0], R.from_rotvec([0, 0, i*.001]).as_quat(), i/60)
            p, rot = obj.target(i/60)
        self.assertLess(np.linalg.norm(p - [.03, 0, 0]), .00101)
        self.assertLess((R.from_matrix(rot).inv()*R.from_rotvec([0, 0, .3])).magnitude(), .01001)

    def test_fast_out_slow_return_one_hundred_cycles(self):
        obj = self.make(alpha=.5)
        tick = 0
        for _ in range(100):
            for x in np.r_[.03, np.linspace(.03, 0, 61), np.zeros(30)]:
                tick += 1
                obj.update([x, 0, 0], R.from_rotvec([x*10, 0, 0]).as_quat(), tick/60)
                p, rot = obj.target(tick/60)
            self.assertLess(np.linalg.norm(p), .00101)
            self.assertLess(R.from_matrix(rot).magnitude(), .01001)

    def test_rotation_crosses_180_without_jump(self):
        obj = self.make(deadband=False, signs=[1, -1, -1])
        previous = np.eye(3)
        for i, deg in enumerate(range(1, 361), 1):
            obj.update([0, 0, 0], R.from_euler("y", deg, degrees=True).as_quat(), i/60)
            _, rot = obj.target(i/60)
            self.assertLess(R.from_matrix(previous.T @ rot).magnitude(), np.deg2rad(1.001))
            previous = rot
        np.testing.assert_allclose(rot, np.eye(3), atol=1e-12)

    def test_control_rate_invariance_and_no_new_samples(self):
        results = []
        for hz in (30, 60, 120):
            obj = self.make(alpha=.05, deadband=False)
            obj.update([.03, 0, 0], R.from_euler("z", .8).as_quat(), 0.)
            for i in range(1, hz+1):
                result = obj.target(i/hz)
            results.append(result)
        for p, rot in results[1:]:
            np.testing.assert_allclose(p, results[0][0], atol=1e-12)
            np.testing.assert_allclose(rot, results[0][1], atol=1e-12)

    def test_dropped_samples_preserve_final_target(self):
        final = []
        for stride in (1, 3, 17):
            obj = self.make(alpha=.4, deadband=False)
            for i in range(1, 301):
                if i % stride == 0 or i == 300:
                    obj.update([i*.0001, 0, 0], R.from_euler("x", i*.001).as_quat(), i/60)
                obj.target(i/60)
            for i in range(301, 421):
                result = obj.target(i/60)
            final.append(result)
        for p, rot in final:
            np.testing.assert_allclose(p, [.03, 0, 0], atol=1e-12)
            np.testing.assert_allclose(rot, R.from_euler("x", .3).as_matrix(), atol=1e-12)

    def test_stationary_noise_and_independent_rotation_deadband(self):
        obj = self.make()
        rng = np.random.default_rng(23)
        for i in range(1, 1001):
            obj.update(rng.uniform(-.0001, .0001, 3),
                       R.from_rotvec(rng.uniform(-.001, .001, 3)).as_quat(), i/60)
            p, rot = obj.target(i/60)
            np.testing.assert_array_equal(p, np.zeros(3))
            np.testing.assert_array_equal(rot, np.eye(3))
        obj.update([.03, 0, 0], R.from_rotvec([.001, 0, 0]).as_quat(), 17.)
        p, rot = obj.target(17.)
        self.assertGreater(p[0], .02)
        np.testing.assert_array_equal(rot, np.eye(3))

    def test_noncommuting_rotations_and_nonzero_anchor(self):
        for frame in ("tool", "base_link"):
            basis = R.from_euler("xyz", [.2, .7, -.8]).as_matrix()
            obj = self.make(deadband=False, frame=frame, mapping=basis, signs=[1, -1, -1])
            h0 = R.from_euler("xyz", [.8, -.3, .1]).as_matrix()
            tcp0 = R.from_euler("xyz", [-.4, .3, .6]).as_matrix()
            obj.start([.2, .1, -.1], R.from_matrix(h0).as_quat(), [.1, .2, .3], tcp0, 0.)
            h = R.from_euler("xyz", [1., .5, -.7]).as_matrix()
            obj.update([.3, .1, -.1], R.from_matrix(h).as_quat(), 1.)
            p, rot = obj.target(1.)
            c = np.diag([1, -1, -1]) @ (np.eye(3) if frame == "tool" else basis.T)
            expected = (tcp0 @ c @ h0.T @ h @ c.T if frame == "tool"
                        else c @ h @ h0.T @ c.T @ tcp0)
            np.testing.assert_allclose(rot, expected, atol=1e-12)
            np.testing.assert_allclose(p, [.1, .2, .3] + basis.T @ np.array([.1, 0, 0]))

    def test_invalid_input_rejected_without_corrupting_anchor(self):
        obj = self.make()
        for quat in ([0, 0, 0, 0], [0, 0, np.nan, 1], [0, 0, 1]):
            with self.assertRaises(ValueError):
                obj.update([0, 0, 0], quat, 1.)
        with self.assertRaises(ValueError):
            self.make(signs=[-1, 1, 1])
        with self.assertRaises(ValueError):
            self.make(frame="base_link", mapping=np.diag([2, 1, 1]))
        obj.update([.02, 0, 0], [0, 0, 0, 1], 1.)
        np.testing.assert_allclose(obj.target(1.)[0], [.02, 0, 0])

    def test_slow_motion_stays_continuous_without_staircase_relatch(self):
        # Sub-t_in/tick creep (0.08 mm < 0.2 mm, 0.8 mrad < 2 mrad) must move
        # on every tick after breaking out of t_out/r_out, rather than freezing
        # into a multi-frame staircase, and then re-latch after rest_confirm_frames.
        obj = self.make(alpha=.85)
        prev_p, prev_R = np.zeros(3), np.eye(3)
        broke_t = broke_r = False
        zero_steps_after_break = 0
        for i in range(1, 181):
            t = i / 60.
            obj.update([i * .00008, 0, 0],
                       R.from_rotvec([0, 0, i * .0008]).as_quat(), t)
            p, rot = obj.target(t)
            dp = np.linalg.norm(p - prev_p)
            dr = R.from_matrix(prev_R.T @ rot).magnitude()
            if broke_t and dp == 0.:
                zero_steps_after_break += 1
            if broke_r and dr == 0.:
                zero_steps_after_break += 1
            if dp > 0.:
                broke_t = True
            if dr > 0.:
                broke_r = True
            prev_p, prev_R = p, rot
        self.assertTrue(broke_t and broke_r)
        self.assertEqual(zero_steps_after_break, 0)

        # Hold stationary with small tremor (< t_in/r_in): re-latches after dwell
        # and then stays bit-exact frozen.
        final_hand_p = np.array([180 * .00008, 0, 0])
        final_hand_rv = np.array([0, 0, 180 * .0008])
        for i in range(181, 190):
            t = i / 60.
            obj.update(final_hand_p, R.from_rotvec(final_hand_rv).as_quat(), t)
            p, rot = obj.target(t)
        self.assertFalse(obj._moving_t)
        self.assertFalse(obj._moving_r)
        latched_p, latched_R = p.copy(), rot.copy()
        rng = np.random.default_rng(7)
        for i in range(190, 250):
            t = i / 60.
            obj.update(final_hand_p + rng.uniform(-.0001, .0001, 3),
                       R.from_rotvec(final_hand_rv + rng.uniform(-.001, .001, 3)).as_quat(), t)
            p, rot = obj.target(t)
            np.testing.assert_array_equal(p, latched_p)
            np.testing.assert_array_equal(rot, latched_R)

    def test_45hz_headset_against_60hz_control_loop_never_relatches_deadband(self):
        # Factory tuning (alpha=0.85, t_in=0.15mm, t_out=0.30mm, r_in=1.5mrad,
        # r_out=3.0mrad) driven by a 45 Hz VR stream against a 57.5 Hz control loop
        # at low speed (8 mm/s and 5 deg/s): beat ticks with no new VR sample must
        # not drop _moving_t/_moving_r back into deadband freeze.
        tuning = SimpleNamespace(
            smooth_alpha=.85,
            deadband_t_in=1.5e-4,
            deadband_t_out=3.0e-4,
            deadband_r_in=1.5e-3,
            deadband_r_out=3.0e-3,
            rest_confirm_frames=3,
        )
        obj = AnchoredPoseTarget(tuning, np.eye(3), np.eye(3), np.ones(3), "tool")
        obj.start(np.zeros(3), [0, 0, 0, 1], np.zeros(3), np.eye(3), 0.)

        vr_dt = 1. / 45.
        ctrl_dt = 1. / 57.5
        next_vr = vr_dt
        prev_p, prev_R = np.zeros(3), np.eye(3)
        stalls = 0
        for step in range(1, 180):
            t = step * ctrl_dt
            while next_vr <= t + 1e-12:
                obj.update([.008 * next_vr, 0, 0],
                           R.from_rotvec([0, 0, np.deg2rad(5.) * next_vr]).as_quat(),
                           next_vr)
                next_vr += vr_dt
            p, rot = obj.target(t)
            if step > 15:
                self.assertTrue(obj._moving_t)
                self.assertTrue(obj._moving_r)
                if np.linalg.norm(p - prev_p) < 1e-9 or R.from_matrix(prev_R.T @ rot).magnitude() < 1e-9:
                    stalls += 1
            prev_p, prev_R = p, rot
        self.assertEqual(stalls, 0)

    def test_rest_dwell_is_control_rate_invariant_and_validates_config(self):
        for bad in (0, -2, True, 1.5):
            tuning = SimpleNamespace(
                smooth_alpha=1., deadband_t_in=.0002, deadband_t_out=.001,
                deadband_r_in=.002, deadband_r_out=.01, rest_confirm_frames=bad,
            )
            with self.assertRaises(ValueError):
                AnchoredPoseTarget(tuning, np.eye(3), np.eye(3), np.ones(3))

        latch_times = []
        for hz in (30, 60, 120):
            tuning = SimpleNamespace(
                smooth_alpha=1., deadband_t_in=.0002, deadband_t_out=.001,
                deadband_r_in=.002, deadband_r_out=.01, rest_confirm_frames=6,
            )
            obj = AnchoredPoseTarget(tuning, np.eye(3), np.eye(3), np.ones(3))
            obj.start(np.zeros(3), [0, 0, 0, 1], np.zeros(3), np.eye(3), 0.)
            obj.update([.01, 0, 0], [0, 0, 0, 1], 1. / hz)
            obj.target(1. / hz)
            self.assertTrue(obj._moving_t)
            t_latched = None
            for step in range(2, 4 * hz):
                t = step / hz
                obj.target(t)
                if not obj._moving_t:
                    t_latched = t - (1. / hz)
                    break
            self.assertIsNotNone(t_latched)
            latch_times.append(t_latched)
        for t_latched in latch_times:
            self.assertAlmostEqual(t_latched, 6. / 60., delta=1. / 30. + 1e-9)

    def test_wireless_burst_gaps_stay_smooth_and_never_overshoot_stop(self):
        # Factory alpha=0.35 critically-damped 2-pole filter receiving 3-tick
        # (~52 ms) wireless bursts at 200 mm/s and 120 deg/s against a 57.5 Hz
        # control loop: velocity must stay continuous across stale ticks without
        # collapsing to near zero, and an abrupt stop must have zero overshoot.
        tuning = SimpleNamespace(
            smooth_alpha=.35,
            deadband_t_in=1.5e-4,
            deadband_t_out=3.0e-4,
            deadband_r_in=1.5e-3,
            deadband_r_out=3.0e-3,
            rest_confirm_frames=3,
        )
        obj = AnchoredPoseTarget(tuning, np.eye(3), np.eye(3), np.ones(3), "tool")
        obj.start(np.zeros(3), [0, 0, 0, 1], np.zeros(3), np.eye(3), 0.)

        ctrl_dt = 1. / 57.5
        prev_p, prev_R = np.zeros(3), np.eye(3)
        cruise_dp, cruise_dr = [], []
        stop_step = 45
        final_x = .2 * (stop_step * ctrl_dt)
        final_ang = np.deg2rad(120.) * (stop_step * ctrl_dt)
        for step in range(1, 95):
            t = step * ctrl_dt
            if step <= stop_step and step % 3 == 0:
                obj.update([.2 * t, 0, 0],
                           R.from_rotvec([0, 0, np.deg2rad(120.) * t]).as_quat(),
                           t)
            elif step > stop_step:
                # Headset keeps streaming stationary samples after the hand stops.
                obj.update([final_x, 0, 0],
                           R.from_rotvec([0, 0, final_ang]).as_quat(),
                           t)
            p, rot = obj.target(t)
            if 12 <= step <= stop_step:
                cruise_dp.append(float(p[0] - prev_p[0]))
                cruise_dr.append(float(R.from_matrix(prev_R.T @ rot).magnitude()))
            if step > stop_step:
                self.assertLessEqual(p[0], final_x + 1e-12)
                self.assertLessEqual(
                    R.from_matrix(rot).magnitude(), final_ang + 1e-12)
            prev_p, prev_R = p, rot

        self.assertGreater(min(cruise_dp) / max(cruise_dp), .55)
        self.assertGreater(min(cruise_dr) / max(cruise_dr), .55)
        np.testing.assert_allclose(prev_p, [final_x, 0, 0], atol=1e-4)

    def test_noncommuting_2pole_rotation_is_control_rate_invariant(self):
        results = []
        for hz in (30, 60, 120):
            obj = self.make(alpha=.35, deadband=False)
            obj.update([.01, -.02, .005],
                       R.from_euler("xyz", [.4, -.5, .3]).as_quat(), 0.)
            for i in range(1, hz // 3 + 1):
                obj.target(i / hz)
            obj.update([.03, .01, -.01],
                       R.from_euler("xyz", [-.3, .6, .7]).as_quat(), 1. / 3.)
            for i in range(hz // 3 + 1, hz + 1):
                result = obj.target(i / hz)
            results.append(result)
        for p, rot in results[1:]:
            np.testing.assert_allclose(p, results[0][0], atol=1e-12)
            np.testing.assert_allclose(rot, results[0][1], atol=1e-12)

    def test_high_speed_motion_adaptively_reduces_group_delay_without_overshoot_or_rate_drift(self):
        # 1) High-speed sweep (0.90 m/s) under factory smooth_alpha=0.35 must cut
        #    group delay by > 75% vs fixed base omega and stop with zero overshoot.
        tuning = SimpleNamespace(
            smooth_alpha=.35,
            deadband_t_in=1.5e-4,
            deadband_t_out=3.0e-4,
            deadband_r_in=1.5e-3,
            deadband_r_out=3.0e-3,
            rest_confirm_frames=3,
        )
        adaptive = AnchoredPoseTarget(tuning, np.eye(3), np.eye(3), np.ones(3), "tool")
        fixed = AnchoredPoseTarget(tuning, np.eye(3), np.eye(3), np.ones(3), "tool")
        fixed._omega_fast = fixed._omega_base
        adaptive.start(np.zeros(3), [0, 0, 0, 1], np.zeros(3), np.eye(3), 0.)
        fixed.start(np.zeros(3), [0, 0, 0, 1], np.zeros(3), np.eye(3), 0.)

        dt = 1. / 60.
        stop_t = 0.40
        v_lin = 0.90
        final_x = v_lin * stop_t
        lag_adapt_mm = lag_fixed_mm = 0.
        for step in range(1, 70):
            t = step * dt
            x_in = v_lin * min(t, stop_t)
            adaptive.update([x_in, 0, 0], [0, 0, 0, 1], t)
            fixed.update([x_in, 0, 0], [0, 0, 0, 1], t)
            pa, _ = adaptive.target(t)
            pf, _ = fixed.target(t)
            if step == 21:
                lag_adapt_mm = (x_in - pa[0]) * 1000.
                lag_fixed_mm = (x_in - pf[0]) * 1000.
            if t > stop_t:
                self.assertLessEqual(pa[0], final_x + 1e-12)
        self.assertGreater(lag_fixed_mm, 25.)
        self.assertLess(lag_adapt_mm, 7.)
        self.assertLess(lag_adapt_mm, lag_fixed_mm * 0.25)

        # 2) Control-rate invariance (30 / 60 / 120 Hz) remains bit-exact during
        #    multi-sample high-speed motion where _omega scales dynamically.
        results = []
        for hz in (30, 60, 120):
            obj = self.make(alpha=.35, deadband=False)
            obj.update([.05, -.02, .01], R.from_euler("xyz", [.3, -.4, .2]).as_quat(), 0.)
            for seg in range(1, 16):
                i0 = ((seg - 1) * hz) // 15 + 1
                i1 = (seg * hz) // 15
                for i in range(i0, i1 + 1):
                    out = obj.target(i / hz)
                if seg < 15:
                    ts = seg / 15.
                    obj.update(
                        [.05 + .8 * ts, -.02, .01],
                        R.from_euler("xyz", [.3 + 3.5 * ts, -.4, .2]).as_quat(),
                        ts,
                    )
            results.append(out)
        for p, rot in results[1:]:
            np.testing.assert_allclose(p, results[0][0], atol=1e-12)
            np.testing.assert_allclose(rot, results[0][1], atol=1e-12)


if __name__ == "__main__":
    unittest.main()
