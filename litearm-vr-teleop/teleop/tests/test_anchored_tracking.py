"""Real PyBullet DIRECT integration regressions for anchored TCP tracking.

Run with PYTHONPATH=src python -m unittest discover -s tests
-p test_anchored_tracking.py. No wall-clock sleeps, ROS, sockets or hardware.
"""
import unittest
from unittest.mock import call, patch

import numpy as np
import pybullet as p
from scipy.spatial.transform import Rotation as R

from litearm_teleop.teleop_sim import (
    HomeOutOfRangeError,
    LiteArmTeleopSim,
    SimConfig,
    Tuning,
)


IDENTITY_QUAT = [0., 0., 0., 1.]
DT = 1. / 60.


class AnchoredTrackingTests(unittest.TestCase):
    def setUp(self):
        self.sims = []

    def tearDown(self):
        for sim in self.sims:
            sim.close()

    def make(self, dual=False, tracking=None, backend="pybullet", **tuning_args):
        # Long replay horizons deliberately disable unrelated timeout guards;
        # timeout behavior has a separate test with production defaults.
        limits = dict(input_timeout=100., stall_timeout=100.)
        limits.update(tracking or {})
        tune = Tuning(tracking=limits, **tuning_args)
        sim = LiteArmTeleopSim(viewer="rviz", dual=dual, tuning=tune, ik_backend=backend)
        self.sims.append(sim)
        return sim, next(iter(sim.arms().values()))

    @staticmethod
    def tcp(arm):
        p, q = arm._eef_pose()
        rot = R.from_quat(q).as_matrix()
        return p + rot @ arm._tcp_offset, rot

    def assert_tracking(self, arm, pos_tol=.0012, rot_tol=.012):
        self.assertIsNone(arm._hold_reason)
        actual_p, actual_R = self.tcp(arm)
        wanted_p, wanted_R = arm._target.raw_target()
        self.assertLess(np.linalg.norm(actual_p - wanted_p), pos_tol)
        self.assertLess(R.from_matrix(wanted_R @ actual_R.T).magnitude(), rot_tol)

    def test_exact_backend_tracks_persistent_pose(self):
        _, arm = self.make(backend="exact")
        arm.start([0, 0, 0], IDENTITY_QUAT, 0.)
        for i in range(1, 361):
            arm.update_pose([min(i, 100)*.0001, 0, 0], IDENTITY_QUAT, i*DT)
            arm.tick(i*DT)
        self.assert_tracking(arm)

    def test_gui_drains_pending_events_periodically_without_moving_the_arm(self):
        # Use a real physics client without requiring a display in CI.
        connect = p.connect
        with (
            patch.object(p, "connect", side_effect=lambda mode: connect(p.DIRECT)),
            patch.object(p, "configureDebugVisualizer", wraps=p.configureDebugVisualizer) as gui,
        ):
            sim = LiteArmTeleopSim(viewer="gui", side=True)
        self.sims.append(sim)
        gui.assert_any_call(p.COV_ENABLE_MOUSE_PICKING, 0, physicsClientId=sim._cid)
        before = sim.get_joint_states()
        with (
            patch("litearm_teleop.teleop_sim.time.monotonic", side_effect=[1., 1.05, 1.11]),
            patch.object(p, "stepSimulation", wraps=p.stepSimulation) as step,
            patch.object(p, "getKeyboardEvents") as keys,
        ):
            sim.poll_keyboard()
            sim.poll_keyboard()
            sim.poll_keyboard()
        self.assertEqual(step.call_args_list, [call(physicsClientId=sim._cid)] * 2)
        keys.assert_not_called()
        np.testing.assert_allclose(sim.get_joint_states()[1], before[1], atol=1e-12, rtol=0)

    def test_pause_discards_the_anchor_and_cached_samples(self):
        _, arm = self.make()
        arm.start([0, 0, 0], IDENTITY_QUAT, 0.)
        arm.update_pose([.01, 0, 0], IDENTITY_QUAT, DT)
        self.assertTrue(arm._target.started)
        self.assertIsNotNone(arm._last_hand)

        arm.pause()

        self.assertFalse(arm._active)
        self.assertFalse(arm._target.started)
        self.assertIsNone(arm._pending_hand)
        self.assertIsNone(arm._last_hand)
        # Re-anchoring on the next grip starts from the new pose, not the old one.
        arm.start([1.0, 0, 0], IDENTITY_QUAT, 2 * DT)
        np.testing.assert_allclose(arm._target.hand_p0, [1.0, 0, 0])

    def test_direct_viewer_does_not_step_physics_to_drain_gui_events(self):
        sim, _ = self.make()
        with patch.object(p, "stepSimulation") as step:
            sim.poll_keyboard()
        step.assert_not_called()

    def test_none_viewer_connects_direct_without_any_gui(self):
        """`none` = 调用方自己显示：pybullet 只开 DIRECT，不碰 GUI 的同步 IPC。"""
        connect = p.connect
        with (
            patch.object(p, "connect", side_effect=lambda mode: connect(p.DIRECT)) as conn,
            patch.object(p, "configureDebugVisualizer", wraps=p.configureDebugVisualizer) as gui,
        ):
            sim = LiteArmTeleopSim(viewer="none", side=True)
        self.sims.append(sim)
        conn.assert_called_once_with(p.DIRECT)
        gui.assert_not_called()
        with patch.object(p, "stepSimulation") as step:
            sim.poll_keyboard()
        step.assert_not_called()

    def test_pin_backend_tracks_persistent_pose(self):
        try:
            import pink
        except ImportError:
            self.skipTest("optional pin-pink not installed")
        _, arm = self.make(backend="pin", manipulability_cost=0.)
        arm.start([0, 0, 0], IDENTITY_QUAT, 0.)
        for i in range(1, 241):
            arm.update_pose([min(i, 60)*.0001, 0, 0], IDENTITY_QUAT, i*DT)
            arm.tick(i*DT)
        self.assert_tracking(arm)

    def test_stalled_solver_stays_active_and_recovers_without_new_grip(self):
        _, arm = self.make(tracking={"stall_timeout": .2})
        arm.start([0, 0, 0], IDENTITY_QUAT, 0.)
        solver = arm._step_pybullet
        arm._step_pybullet = lambda *args: None  # model an infeasible stationary solver
        for i in range(1, 31):
            arm.update_pose([.02, 0, 0], IDENTITY_QUAT, i*DT)
            arm.tick(i*DT)
        self.assertTrue(arm._active)
        self.assertIsNone(arm._hold_reason)
        wanted = arm._target.raw_target()[0]
        before = np.linalg.norm(self.tcp(arm)[0] - wanted)
        self.assertGreater(before, .015)
        # A feasible solve returns without a grip edge or anchor reset.
        arm._step_pybullet = solver
        for i in range(31, 271):
            arm.update_pose([.02, 0, 0], IDENTITY_QUAT, i*DT)
            arm.tick(i*DT)
        self.assertTrue(arm._active)
        self.assert_tracking(arm)

    def test_exact_failure_uses_bounded_motion_then_recovers(self):
        from litearm_teleop.exact_ik import TaskVelocitySolution, FAIL_BOX

        max_v, max_a = .12, .35
        _, arm = self.make(backend="exact", tracking={
            "max_joint_velocity": max_v, "max_joint_acceleration": max_a})
        arm.start([0, 0, 0], IDENTITY_QUAT, 0.)
        initial_q = previous_q = arm._get_q().copy()
        previous_v = np.zeros_like(previous_q)
        failed = TaskVelocitySolution(np.zeros_like(previous_q), failure=FAIL_BOX)
        with patch("litearm_teleop.teleop_sim.exact_task_velocity", return_value=failed):
            for i in range(1, 31):
                arm.update_pose([.01, 0, 0], IDENTITY_QUAT, i*DT)
                arm.tick(i*DT)
                current_q = arm._get_q()
                velocity = (current_q-previous_q)/DT
                self.assertLessEqual(np.max(np.abs(velocity)), max_v+1e-9)
                self.assertLessEqual(np.max(np.abs(velocity-previous_v))/DT, max_a+1e-7)
                previous_q, previous_v = current_q.copy(), velocity
                self.assertTrue(arm._active)
                self.assertIsNone(arm._hold_reason)
        self.assertGreater(np.linalg.norm(previous_q-initial_q), .001)
        for i in range(31, 361):
            arm.update_pose([.01, 0, 0], IDENTITY_QUAT, i*DT)
            arm.tick(i*DT)
        self.assert_tracking(arm)

    def test_pin_qp_failure_uses_bounded_partial_motion(self):
        _, arm = self.make()

        class FailedPin:
            def solve(self, seed, pos, rotation, dt, info):
                return seed.copy(), False

        arm._pin = FailedPin()
        before_q = arm._get_q().copy()
        before_p, before_R = self.tcp(arm)
        flange_p, _ = arm._eef_pose()
        arm._step_pin(flange_p + np.array([.001, 0., 0.]), before_R, DT)
        delta = arm._get_q() - before_q
        self.assertTrue(np.all(np.isfinite(delta)))
        self.assertGreater(np.linalg.norm(delta), 1e-6)
        self.assertLess(np.linalg.norm(self.tcp(arm)[0] - (before_p + [.001, 0, 0])), .001)
        self.assertLessEqual(np.max(np.abs(delta))/DT, arm._cfg.max_joint_vel + 1e-9)

    def test_operator_lead_does_not_hold_or_reanchor(self):
        # Exceed both old trip thresholds while keeping each input sample valid.
        _, arm = self.make(tracking={"max_position_error": .002,
                                     "max_rotation_error": .01})
        arm.start([0, 0, 0], IDENTITY_QUAT, 0.)
        anchor_p, anchor_R = arm._target.raw_target()
        measured = arm._get_q().copy()
        for i in range(1, 121):
            amount = min(i/10., 1.)
            hand_q = R.from_rotvec([0, 0, .06*amount]).as_quat()
            arm.update_pose([.02*amount, 0, 0], hand_q, i*DT)
            # Perfect execution of previous limited command; target can lead it.
            measured = arm._command_q.copy()
            arm.tick(i*DT, measured_q=measured)
            self.assertTrue(arm._active)
        for i in range(121, 421):
            arm.update_pose([0, 0, 0], IDENTITY_QUAT, i*DT)
            arm.tick(i*DT, measured_q=arm._command_q.copy())
        np.testing.assert_allclose(arm._target.raw_target()[0], anchor_p, atol=1e-12)
        np.testing.assert_allclose(arm._target.raw_target()[1], anchor_R, atol=1e-12)
        self.assert_tracking(arm)

    def test_real_execution_error_still_holds(self):
        _, arm = self.make(tracking={"max_position_error": .002,
                                     "max_rotation_error": .01})
        arm.start([0, 0, 0], IDENTITY_QUAT, 0.)
        measured = arm._command_q.copy()
        measured[0] += .1
        arm.tick(DT, measured_q=measured)
        self.assertFalse(arm._active)
        self.assertIn("实机执行偏差", arm._hold_reason)

    def test_downstream_wrist_slew_is_not_misclassified_as_execution_fault(self):
        sim, _ = self.make(dual=True)
        arm = sim.arms()["right"]
        arm.start([0, 0, 0], IDENTITY_QUAT, 0.)
        measured = arm._command_q.copy()
        downstream_velocity = np.zeros(7)
        hardware_lower = np.array([-2.949607, -1.797689, -2.80998, -3.07178,
                                   -2.80998, -1.553343, -1.553343])
        hardware_upper = np.array([2.949607, 1.797689, 2.80998, .593412,
                                   2.80998, 1.553343, 1.553343])

        # Reproduce the STM32 follow server's 2 rad/s, 3 rad/s^2 downstream
        # trapezoidal slew while the operator pitches the wrist quickly.
        for i in range(1, 181):
            angle = min(i*DT*3., 2.2)
            hand_q = R.from_rotvec([0., angle, 0.]).as_quat()
            arm.update_pose([0, 0, 0], hand_q, i*DT)
            target = np.clip(arm._command_q, hardware_lower, hardware_upper)
            for joint in range(7):
                diff = target[joint]-measured[joint]
                dv = 3.*DT
                stop = downstream_velocity[joint]**2/(2.*3.)
                desired = (0. if diff*downstream_velocity[joint] > 0.
                           and abs(diff) <= stop else
                           (np.copysign(2., diff) if diff else 0.))
                downstream_velocity[joint] = np.clip(
                    downstream_velocity[joint]
                    + np.clip(desired-downstream_velocity[joint], -dv, dv), -2., 2.)
                step = downstream_velocity[joint]*DT
                if diff*step > 0. and abs(step) >= abs(diff):
                    measured[joint] = target[joint]
                    downstream_velocity[joint] = 0.
                else:
                    measured[joint] += step
            arm.tick(i*DT, measured_q=measured, applied_q=measured)
            self.assertTrue(arm._active, arm._hold_reason)

        # Moving the hand back must remain recoverable without a release/regrip.
        for i in range(181, 481):
            amount = max(0., 1.-(i-180)/120.)
            hand_q = R.from_rotvec([0., 2.2*amount, 0.]).as_quat()
            arm.update_pose([0, 0, 0], hand_q, i*DT)
            arm.tick(i*DT, measured_q=measured, applied_q=measured)
            measured = arm._command_q.copy()
        self.assertTrue(arm._active)
        self.assertIsNone(arm._hold_reason)

    def test_confirmed_fast_hand_motion_keeps_original_anchor(self):
        _, arm = self.make()
        arm.start([0, 0, 0], IDENTITY_QUAT, 0.)
        initial_p, initial_R = arm._target.raw_target()
        hand_q = R.from_rotvec([0, 0, 1.]).as_quat()
        arm.update_pose([.2, 0, 0], hand_q, DT)
        self.assertTrue(arm._active)
        self.assertIsNone(arm._hold_reason)
        np.testing.assert_array_equal(arm._target.raw_target()[0], initial_p)
        np.testing.assert_array_equal(arm._target.raw_target()[1], initial_R)
        arm.update_pose([.21, 0, 0], hand_q, 2*DT)
        self.assertTrue(arm._active)
        expected = initial_p + arm._target.translation @ np.array([.21, 0, 0])
        np.testing.assert_allclose(arm._target.raw_target()[0], expected, atol=1e-12)
        self.assertGreater(R.from_matrix(arm._target.raw_target()[1] @ initial_R.T).magnitude(), .9)
        np.testing.assert_array_equal(arm._target.hand_p0, [0, 0, 0])
        np.testing.assert_array_equal(arm._target.tcp_p0, initial_p)
        # Confirming a large target must still respect the command speed limit.
        old_q = arm._command_q.copy()
        arm.tick(2*DT)
        speed = np.max(np.abs(arm._command_q-old_q))/(2*DT)
        self.assertLessEqual(speed, arm._tuning.tracking["max_joint_velocity"] + 1e-9)

    def test_one_frame_pose_spike_does_not_change_target_or_latch(self):
        _, arm = self.make()
        arm.start([0, 0, 0], IDENTITY_QUAT, 0.)
        initial_p, initial_R = arm._target.raw_target()
        arm.update_pose([.2, 0, 0], R.from_rotvec([0, 0, 1.]).as_quat(), DT)
        arm.tick(DT)
        np.testing.assert_array_equal(arm._target.raw_target()[0], initial_p)
        np.testing.assert_array_equal(arm._target.raw_target()[1], initial_R)
        arm.update_pose([0, 0, 0], IDENTITY_QUAT, 2*DT)
        arm.tick(2*DT)
        self.assertTrue(arm._active)
        self.assertIsNone(arm._hold_reason)
        np.testing.assert_array_equal(arm._target.raw_target()[0], initial_p)
        np.testing.assert_array_equal(arm._target.raw_target()[1], initial_R)

    def test_rotation_keeps_tcp_stationary(self):
        _, arm = self.make()
        before, _ = self.tcp(arm)
        arm.start([0, 0, 0], IDENTITY_QUAT, 0.)
        for i in range(1, 241):
            quat = R.from_rotvec([0, 0, .1*min(i/60, 1)]).as_quat()
            arm.update_pose([0, 0, 0], quat, i*DT)
            arm.tick(i*DT)
        after, _ = self.tcp(arm)
        self.assertLess(np.linalg.norm(after-before), .0012)
        self.assert_tracking(arm)

    def test_default_pybullet_slow_motion_reaches_absolute_target(self):
        _, arm = self.make()
        initial, _ = self.tcp(arm)
        arm.start([0, 0, 0], IDENTITY_QUAT, 0.)
        # 0.1 mm/frame was previously swallowed by incremental deadband logic.
        for i in range(1, 301):
            arm.update_pose([i*.0001, 0, 0], IDENTITY_QUAT, i*DT)
            arm.tick(i*DT)
        for i in range(301, 601):
            arm.tick(i*DT)
        final, _ = self.tcp(arm)
        self.assertGreater(final[0] - initial[0], .028)
        self.assert_tracking(arm)

    def test_fast_out_slow_return_position_and_rotation_close(self):
        _, arm = self.make()
        initial_p, initial_R = self.tcp(arm)
        arm.start([0, 0, 0], IDENTITY_QUAT, 0.)
        tick = 0
        # Noncommuting three-axis orientations exercise complete rotation targets.
        # Repeat in one grip so no re-anchoring can conceal accumulated errors.
        for _ in range(10):
            for amount in np.r_[1., np.ones(90), np.linspace(1., 0., 180), np.zeros(90)]:
                tick += 1
                pos = np.array([.012, .003, -.003])*amount
                quat = R.from_euler("xyz", np.array([.06, -.04, .05])*amount).as_quat()
                arm.update_pose(pos, quat, tick*DT)
                arm.tick(tick*DT)
            self.assert_tracking(arm)
            actual_p, actual_R = self.tcp(arm)
            self.assertLess(np.linalg.norm(actual_p-initial_p), .0012)
            self.assertLess(R.from_matrix(initial_R @ actual_R.T).magnitude(), .012)

    def test_limited_joint_motion_keeps_target_and_continues_without_new_input(self):
        _, arm = self.make(tracking={"max_joint_velocity": .05,
                                     "max_joint_acceleration": .2})
        arm.start([0, 0, 0], IDENTITY_QUAT, 0.)
        arm.update_pose([.025, 0, 0], IDENTITY_QUAT, DT)
        saved_p, saved_R = arm._target.raw_target()
        arm.tick(DT)
        first_p, _ = self.tcp(arm)
        first_error = np.linalg.norm(saved_p-first_p)
        self.assertGreater(first_error, .02)
        # Only the control clock advances: IK progress must not overwrite target.
        for i in range(2, 1201):
            arm.tick(i*DT)
        final_p, _ = self.tcp(arm)
        self.assertLess(np.linalg.norm(saved_p-final_p), first_error/10)
        np.testing.assert_array_equal(arm._target.raw_target()[0], saved_p)
        np.testing.assert_array_equal(arm._target.raw_target()[1], saved_R)
        self.assert_tracking(arm)

    def test_release_freezes_and_new_grip_reanchors_without_jump(self):
        _, arm = self.make()
        arm.start([0, 0, 0], IDENTITY_QUAT, 0.)
        arm.update_pose([.03, 0, 0], IDENTITY_QUAT, DT)
        for i in range(1, 6):
            arm.tick(i*DT)
        arm.pause()
        frozen_q = arm._get_q().copy()
        for i in range(6, 121):
            arm.update_pose([.06, 0, 0], IDENTITY_QUAT, i*DT)
            arm.tick(i*DT)
        np.testing.assert_array_equal(arm._get_q(), frozen_q)
        p, rot = self.tcp(arm)
        arm.start([.06, 0, 0], IDENTITY_QUAT, 2.1)
        np.testing.assert_allclose(arm._target.raw_target()[0], p, atol=1e-12)
        np.testing.assert_allclose(arm._target.raw_target()[1], rot, atol=1e-12)
        arm.tick(2.1+DT)
        np.testing.assert_allclose(arm._get_q(), frozen_q, atol=1e-6)

    def test_timeout_holds_and_fresh_pose_alone_does_not_resume(self):
        _, arm = self.make(tracking={"input_timeout": .25})
        arm.start([0, 0, 0], IDENTITY_QUAT, 0.)
        arm.update_pose([.02, 0, 0], IDENTITY_QUAT, DT)
        arm.tick(DT)
        arm.tick(.3)
        self.assertFalse(arm._active)
        self.assertIn("超时", arm._hold_reason)
        frozen_q = arm._get_q().copy()
        arm.update_pose([.02, 0, 0], IDENTITY_QUAT, .31)
        arm.tick(.31)
        np.testing.assert_array_equal(arm._get_q(), frozen_q)
        arm.start([.02, 0, 0], IDENTITY_QUAT, .32)
        self.assertTrue(arm._active)
        self.assertIsNone(arm._hold_reason)

    def test_joint_velocity_and_acceleration_bounds_during_reversal(self):
        max_v, max_a = .12, .35
        _, arm = self.make(tracking={"max_joint_velocity": max_v,
                                     "max_joint_acceleration": max_a})
        arm.start([0, 0, 0], IDENTITY_QUAT, 0.)
        previous_q = arm._get_q().copy()
        previous_velocity = np.zeros(7)
        for i in range(1, 901):
            x = .025 if i < 300 else (-.015 if i < 600 else 0.)
            arm.update_pose([x, 0, 0], IDENTITY_QUAT, i*DT)
            arm.tick(i*DT)
            q = arm._get_q()
            velocity = (q-previous_q)/DT
            acceleration = (velocity-previous_velocity)/DT
            self.assertLessEqual(np.max(np.abs(velocity)), max_v+1e-9)
            self.assertLessEqual(np.max(np.abs(acceleration)), max_a+1e-7)
            previous_q, previous_velocity = q.copy(), velocity
        self.assertIsNone(arm._hold_reason)

    def test_dual_arms_targets_and_joint_states_are_independent(self):
        sim, _ = self.make(dual=True)
        left, right = sim.arms()["left"], sim.arms()["right"]
        for arm in (left, right):
            arm.start([0, 0, 0], IDENTITY_QUAT, 0.)
        right_q = right._get_q().copy()
        right_p, right_R = right._target.raw_target()
        for i in range(1, 301):
            left.update_pose([min(i, 120)*.0001, 0, 0], IDENTITY_QUAT, i*DT)
            sim.tick(i*DT)
        np.testing.assert_allclose(right._get_q(), right_q, atol=1e-6)
        np.testing.assert_array_equal(right._target.raw_target()[0], right_p)
        np.testing.assert_array_equal(right._target.raw_target()[1], right_R)
        self.assert_tracking(left)
        self.assert_tracking(right)
        # Releasing left must not stop right's control state.
        left.pause()
        self.assertFalse(left._active)
        self.assertTrue(right._active)

    def test_smooth_homing_returns_to_home_smoothly(self):
        sim, arm = self.make()
        # Offset joints away from home
        q_offset = np.array([0.3, -0.2, 0.4, -0.3, 0.2, -0.4, 0.1])
        arm._set_q(arm._home + q_offset)
        self.assertFalse(np.allclose(arm._get_q(), arm._home, atol=1e-3))

        # Start homing
        started = arm.start_homing(now=0.0)
        self.assertTrue(started)
        self.assertTrue(arm.is_homing())

        # Step through homing duration
        duration = arm._homing_duration
        prev_q = arm._get_q().copy()
        for i in range(1, int(duration / DT) + 15):
            sim.tick(i * DT)
            q = arm._get_q()
            vel = (q - prev_q) / DT
            # Check velocities are bounded and finite
            self.assertLessEqual(np.max(np.abs(vel)), 3.0)
            prev_q = q.copy()

        # After duration finishes, arm is exactly home and homing is complete
        self.assertFalse(arm.is_homing())
        np.testing.assert_allclose(arm._get_q(), arm._home, atol=1e-4)

    def test_pybullet_ik_pure_rotation_converges_without_position_drift(self):
        _, arm = self.make(backend="pybullet")
        pos0, quat0 = arm._eef_pose()
        R0 = R.from_quat(quat0).as_matrix()
        Rd = R0 @ R.from_rotvec([np.deg2rad(15.0), 0.0, 0.0]).as_matrix()
        info = {}
        _, ok = arm.ik(pos0, Rd, info=info)
        self.assertTrue(ok)
        self.assertLess(info["err_pos"], 0.002)
        self.assertLess(info["err_rot"], 0.01)

    def test_single_side_and_single_upright_override(self):
        sim_side = LiteArmTeleopSim(viewer="rviz", side=True)
        self.sims.append(sim_side)
        self.assertEqual(list(sim_side.arms().keys()), ["left"])
        sim_up = LiteArmTeleopSim(viewer="rviz", side=True, upright=True)
        self.sims.append(sim_up)
        self.assertEqual(list(sim_up.arms().keys()), ["right"])

    def test_low_speed_45hz_vr_stream_tracks_without_deadband_stalls(self):
        _, arm = self.make(backend="pybullet")
        arm.start([0, 0, 0], IDENTITY_QUAT, 0.)
        vr_dt = 1. / 45.
        next_vr = vr_dt
        prev_q = arm._command_q.copy()
        zero_ticks = 0
        for step in range(1, 181):
            t = step * DT
            while next_vr <= t + 1e-12:
                arm.update_pose([.008 * next_vr, 0, 0], IDENTITY_QUAT, next_vr)
                next_vr += vr_dt
            arm.tick(t)
            if step > 20 and np.max(np.abs(arm._command_q - prev_q)) < 1e-7:
                zero_ticks += 1
            prev_q = arm._command_q.copy()
        self.assertEqual(zero_ticks, 0)
        self.assert_tracking(arm)

    def test_normal_speed_wireless_packet_gaps_avoid_mid_sweep_stalls_and_overshoot(self):
        _, arm = self.make(backend="pybullet")
        arm.start([0, 0, 0], IDENTITY_QUAT, 0.)
        # Deterministic 41 Hz wireless pattern with 2- and 3-tick Wi-Fi gaps
        # during a 150 mm/s cruise, followed by an abrupt stop at t=1.2s.
        gap_ticks = (1, 1, 2, 1, 3, 1, 2, 1)
        next_sample_step = 1
        gap_idx = 0
        stop_step = 72
        final_x = .15 * (stop_step * DT)
        cmds = [arm._command_q.copy()]
        for step in range(1, 130):
            t = step * DT
            if step <= stop_step and step >= next_sample_step:
                arm.update_pose([.15 * t, 0, 0], IDENTITY_QUAT, t)
                next_sample_step = step + gap_ticks[gap_idx % len(gap_ticks)]
                gap_idx += 1
            elif step > stop_step:
                arm.update_pose([final_x, 0, 0], IDENTITY_QUAT, t)
            arm.tick(t)
            cmds.append(arm._command_q.copy())
        cmds = np.asarray(cmds)
        speeds = np.linalg.norm(np.diff(cmds, axis=0) / DT, axis=1)
        cruise_speeds = speeds[18:stop_step]
        self.assertGreater(float(np.min(cruise_speeds) / np.mean(cruise_speeds)), .40)
        direction = cmds[-1] - cmds[0]
        direction /= np.linalg.norm(direction)
        overshoot = float(np.max((cmds[stop_step:] - cmds[-1]) @ direction))
        self.assertLessEqual(overshoot, 1e-4)
        self.assert_tracking(arm)

    def _make_upright_bench_arm(self, guard=True, escape=True):
        tune = Tuning(tracking={"input_timeout": 100., "stall_timeout": 100.})
        sim = LiteArmTeleopSim(viewer="rviz", dual=False, upright=True,
                               tuning=tune, ik_backend="pybullet")
        self.sims.append(sim)
        arm = sim.arms()["right"]
        lo = arm._model_lower.copy()
        hi = arm._model_upper.copy()
        hi[3] = 0.017547  # bench STM32 J4 upper limit (+1.0 deg)
        arm.set_hardware_limits(lo, hi)
        arm._j4_guard_enabled = guard
        arm._j4_escape_enabled = escape
        return arm

    def test_j4_pullback_after_outward_extension_flexes_and_returns_to_start(self):
        def run_wedging_push_pull(enabled):
            arm = self._make_upright_bench_arm(guard=enabled, escape=enabled)
            arm.start([0., 0., 0.], IDENTITY_QUAT, 0.)
            q_start_deg = np.rad2deg(arm._command_q.copy())
            start_tcp, _ = self.tcp(arm)
            sh_p = arm._shoulder_position()
            u_out = (start_tcp - sh_p) / np.linalg.norm(start_tcp - sh_p)
            push_steps, hold_steps, pull_steps, settle_steps = 80, 30, 80, 60
            prev_v = np.zeros(7)
            cfg = arm._tuning.tracking
            q_hist = []
            for s in range(1, push_steps + hold_steps + 1):
                frac = min(1., s / push_steps)
                rot_q = R.from_rotvec([-0.35 * frac, 0., 0.]).as_quat()
                hand_d = arm._target.translation.T @ (u_out * (.26 * frac))
                arm.update_pose(hand_d, rot_q, s * DT)
                arm.tick(s * DT)
                v = arm._command_velocity.copy()
                self.assertLessEqual(np.max(np.abs(v)), cfg["max_joint_velocity"] + 1e-9)
                self.assertLessEqual(np.max(np.abs(v - prev_v)) / DT, cfg["max_joint_acceleration"] + 1e-6)
                prev_v = v
                q_hist.append(np.rad2deg(arm._command_q.copy()))
            j4_peak = arm._command_q[3]
            resp_ticks = None
            for k in range(1, pull_steps + settle_steps + 1):
                s = push_steps + hold_steps + k
                frac = max(0., 1. - k / pull_steps)
                rot_q = R.from_rotvec([-0.35 * frac, 0., 0.]).as_quat()
                hand_d = arm._target.translation.T @ (u_out * (.26 * frac))
                arm.update_pose(hand_d, rot_q, s * DT)
                arm.tick(s * DT)
                v = arm._command_velocity.copy()
                self.assertLessEqual(np.max(np.abs(v)), cfg["max_joint_velocity"] + 1e-9)
                self.assertLessEqual(np.max(np.abs(v - prev_v)) / DT, cfg["max_joint_acceleration"] + 1e-6)
                prev_v = v
                q_hist.append(np.rad2deg(arm._command_q.copy()))
                if resp_ticks is None and (j4_peak - arm._command_q[3]) > .02:
                    resp_ticks = k
            q_arr = np.asarray(q_hist)
            vel_deg = np.diff(q_arr, axis=0) / DT
            revs = ((vel_deg[:-1] * vel_deg[1:] < 0.) & (np.abs(np.diff(vel_deg, axis=0)) > 5.)).sum(axis=0)
            end_tcp, _ = self.tcp(arm)
            posture_drift_deg = float(np.max(np.abs(q_arr[-1] - q_start_deg)))
            return resp_ticks, float(np.linalg.norm(end_tcp - start_tcp)), revs, posture_drift_deg, arm

        off_ticks, off_return_err, _, _, _ = run_wedging_push_pull(False)
        on_ticks, on_return_err, on_revs, on_drift_deg, arm_on = run_wedging_push_pull(True)
        self.assertIsNone(off_ticks)
        self.assertGreater(off_return_err, .15)
        self.assertIsNotNone(on_ticks)
        self.assertLessEqual(int(np.max(on_revs)), 2)
        self.assertLess(on_return_err, .0012)
        self.assertLess(on_drift_deg, 0.1)
        self.assert_tracking(arm_on)

    def test_j4_compensation_has_no_chatter_during_extended_hold_across_mounts(self):
        dts = (0.013, 0.020, 0.014, 0.019, 0.016, 0.018)
        for side_mount, arm_key in ((False, "right"), (True, "left")):
            reaches = {}
            for enabled in (False, True):
                tune = Tuning(tracking={"input_timeout": 100., "stall_timeout": 100.})
                sim = LiteArmTeleopSim(
                    viewer="rviz", dual=False, side=side_mount, upright=(not side_mount),
                    tuning=tune, ik_backend="pybullet",
                )
                self.sims.append(sim)
                arm = sim.arms()[arm_key]
                lo = arm._model_lower.copy()
                hi = arm._model_upper.copy()
                hi[3] = 0.017547
                arm.set_hardware_limits(lo, hi)
                arm._j4_guard_enabled = enabled
                arm._j4_escape_enabled = enabled
                arm.start([0., 0., 0.], IDENTITY_QUAT, 0.)
                q_start_deg = np.rad2deg(arm._command_q.copy())
                start_tcp, _ = self.tcp(arm)
                sh_p = arm._shoulder_position()
                u_out = (start_tcp - sh_p) / np.linalg.norm(start_tcp - sh_p)
                max_reach = 0.
                q_hist = []
                t_hist = []
                t = 0.
                for s in range(1, 231):
                    t += dts[s % len(dts)]
                    if s <= 60:
                        f = s / 60.
                    elif s <= 120:
                        f = 1.
                    elif s <= 180:
                        f = max(0., 1. - (s - 120) / 60.)
                    else:
                        f = 0.
                    hand_d = arm._target.translation.T @ (u_out * (.45 * f))
                    arm.update_pose(hand_d, IDENTITY_QUAT, t)
                    arm.tick(t)
                    cur_tcp, _ = self.tcp(arm)
                    max_reach = max(max_reach, float(np.linalg.norm(cur_tcp - sh_p)))
                    q_hist.append(np.rad2deg(arm._command_q.copy()))
                    t_hist.append(t)
                reaches[enabled] = max_reach
                if enabled:
                    q_arr = np.asarray(q_hist)
                    dt_arr = np.diff(np.asarray(t_hist))[:, None]
                    hold_steps_deg = np.diff(q_arr[85:118], axis=0)
                    hold_flips = ((hold_steps_deg[:-1] * hold_steps_deg[1:] < 0.)
                                  & (np.abs(np.diff(hold_steps_deg, axis=0)) > 1e-3)).sum()
                    self.assertEqual(int(hold_flips), 0)
                    self.assertLess(float(np.max(np.abs(np.diff(q_arr[100:118], axis=0)))), 0.005)
                    self.assertLess(float(np.max(np.abs(np.diff(q_arr[85:118, 3])))), 0.001)
                    vel_deg = np.diff(q_arr, axis=0) / dt_arr
                    j4_revs = int(((vel_deg[:-1, 3] * vel_deg[1:, 3] < 0.)
                                   & (np.abs(np.diff(vel_deg[:, 3])) > 5.)).sum())
                    self.assertLessEqual(j4_revs, 2)
                    end_tcp, _ = self.tcp(arm)
                    self.assertLess(float(np.linalg.norm(end_tcp - start_tcp)), .0012)
                    self.assertLess(float(np.max(np.abs(q_arr[-1] - q_start_deg))), 0.1)
            self.assertLess(reaches[False] - reaches[True], .001)

    def test_j4_escape_recovers_from_already_stuck_extension_limit_pose(self):
        # Field stuck poses (indices 3921 and 4056 from 20261217-091114 bench log)
        stuck_poses_deg = [
            [4.83, 20.37, 13.22, 1.005, -111.27, -13.76, 52.68],
            [-13.46, 2.94, 24.73, 1.005, -101.45, -13.14, 80.34],
        ]
        for q_deg in stuck_poses_deg:
            for enabled in (False, True):
                arm = self._make_upright_bench_arm(guard=enabled, escape=enabled)
                q_init = np.clip(np.radians(q_deg), arm._lower, arm._upper)
                arm._set_q(q_init)
                arm.start([0., 0., 0.], IDENTITY_QUAT, 0.)
                sh_p = arm._shoulder_position()
                ee_0, _ = self.tcp(arm)
                u_in = (sh_p - ee_0) / np.linalg.norm(sh_p - ee_0)
                j4_0 = arm._command_q[3]
                resp_tick = None
                q_hist = []
                for step in range(1, 55):
                    t = step * DT
                    hand_d = arm._target.translation.T @ (u_in * min(.15, .30 * t))
                    arm.update_pose(hand_d, IDENTITY_QUAT, t)
                    arm.tick(t)
                    q_hist.append(np.rad2deg(arm._command_q.copy()))
                    if resp_tick is None and (j4_0 - arm._command_q[3]) > .02:
                        resp_tick = step
                if not enabled:
                    self.assertIsNone(resp_tick)
                else:
                    q_arr = np.asarray(q_hist)
                    vel_deg = np.diff(q_arr, axis=0) / DT
                    revs = ((vel_deg[:-1] * vel_deg[1:] < 0.)
                            & (np.abs(np.diff(vel_deg, axis=0)) > 5.)).sum(axis=0)
                    self.assertIsNotNone(resp_tick)
                    self.assertLessEqual(resp_tick, 4)
                    self.assertLess(arm._command_q[3], np.deg2rad(-50.0))
                    self.assertLessEqual(int(np.max(revs)), 2)
                    self.assertIsNotNone(arm._j4_trigger_tick)

    def test_j4_guard_and_escape_ignore_static_wrist_rotation_and_tangential_motion(self):
        arm = self._make_upright_bench_arm(guard=True, escape=True)
        q_near = np.clip(np.radians([0.0, 15.0, 0.0, -2.0, -90.0, 0.0, 0.0]),
                         arm._lower, arm._upper)
        arm._set_q(q_near)
        arm.start([0., 0., 0.], IDENTITY_QUAT, 0.)

        # 1) Static pose: neither escape nor candidate replacement triggers.
        for step in range(1, 15):
            arm.update_pose([0., 0., 0.], IDENTITY_QUAT, step * DT)
            arm.tick(step * DT)
            self.assertFalse(arm._last_ik_info.get("j4_escape_active", False))
            self.assertEqual(arm._last_ik_info.get("j4_selected", "orig"), "orig")

        # 2) Pure wrist rotation: never triggers escape.
        for step in range(15, 45):
            rot_q = R.from_rotvec([0., 0., .15 * ((step - 14) / 30.)]).as_quat()
            arm.update_pose([0., 0., 0.], rot_q, step * DT)
            arm.tick(step * DT)
            self.assertFalse(arm._j4_escape_active)

        # 3) Tangential motion orthogonal to shoulder-TCP ray: never triggers escape.
        sh_p = arm._shoulder_position()
        cur_tcp, _ = self.tcp(arm)
        u_ext = (cur_tcp - sh_p) / np.linalg.norm(cur_tcp - sh_p)
        u_tan = np.cross(u_ext, [1., 0., 0.])
        u_tan /= np.linalg.norm(u_tan)
        for step in range(45, 75):
            hand_d = arm._target.translation.T @ (u_tan * (.02 * ((step - 44) / 30.)))
            arm.update_pose(hand_d, rot_q, step * DT)
            arm.tick(step * DT)
            self.assertFalse(arm._j4_escape_active)

        # 4) state_seed=True + rest_q restores PyBullet joint state even on NaN solver return,
        # and pause() clears all J4 latches.
        q_saved = arm._get_q().copy()
        seed_far = np.clip(q_saved - 0.5, arm._lower, arm._upper)
        with patch.object(p, "calculateInverseKinematics", return_value=[float("nan")] * 7):
            q_out, ok = arm.ik([0.2, 0.2, 0.4], np.eye(3),
                               q_seed=seed_far, state_seed=True, rest_q=q_saved)
        self.assertFalse(ok)
        np.testing.assert_allclose(q_out, q_saved, atol=1e-12)
        np.testing.assert_allclose(arm._get_q(), q_saved, atol=1e-12)
        arm._j4_guard_latched = True
        arm._j4_escape_active = True
        arm._j4_stuck_ticks = 3
        arm.pause()
        self.assertFalse(arm._j4_guard_latched)
        self.assertFalse(arm._j4_escape_active)
        self.assertEqual(arm._j4_stuck_ticks, 0)

    def test_medium_high_speed_tracking_retains_full_upstream_bandwidth(self):
        arm = self._make_upright_bench_arm(guard=True, escape=True)
        arm.start([0., 0., 0.], IDENTITY_QUAT, 0.)
        peak_speed = 0.
        peak_accel = 0.
        prev_v = np.zeros(7)
        for step in range(1, 131):
            t = step * DT
            y = .22 * np.sin(2. * np.pi * 1.2 * min(t, 1.25))
            arm.update_pose([0., float(y), 0.], IDENTITY_QUAT, t)
            arm.tick(t)
            v = arm._command_velocity.copy()
            peak_speed = max(peak_speed, float(np.max(np.abs(v))))
            peak_accel = max(peak_accel, float(np.max(np.abs(v - prev_v)) / DT))
            prev_v = v
        # Must not be throttled down to follow_server's 12 rad/s^2 acceleration cap.
        self.assertGreater(peak_speed, 2.2)
        self.assertGreater(peak_accel, 20.0)
        self.assert_tracking(arm)

    def test_fast_approach_to_joint_limit_brakes_smoothly_without_slam_velocity(self):
        arm = self._make_upright_bench_arm(guard=True, escape=True)
        lo = arm._lower.copy()
        hi = arm._upper.copy()
        limit_j1 = float(arm._command_q[0] + 0.35)
        hi[0] = limit_j1
        arm.set_hardware_limits(lo, hi)
        arm.start([0., 0., 0.], IDENTITY_QUAT, 0.)

        cfg = arm._tuning.tracking
        prev_v = np.zeros(7)
        peak_j1_speed = 0.0
        v_at_limit = None
        for step in range(1, 91):
            t = step * DT
            # Fast lateral sweep that drives J1 well past hi[0] while other joints also move.
            frac = min(1.0, step / 15.0)
            hand_d = arm._target.translation.T @ np.array([-0.45 * frac, 0.10 * frac, 0.0])
            arm.update_pose(hand_d, IDENTITY_QUAT, t)
            arm.tick(t)
            v = arm._command_velocity.copy()
            self.assertLessEqual(float(np.max(np.abs(v))), cfg["max_joint_velocity"] + 1e-9)
            self.assertLessEqual(float(np.max(np.abs(v - prev_v))) / DT, cfg["max_joint_acceleration"] + 1e-6)
            self.assertIsNone(arm._hold_reason)
            peak_j1_speed = max(peak_j1_speed, float(v[0]))
            if v_at_limit is None and (limit_j1 - float(arm._command_q[0])) < 1e-5:
                v_at_limit = float(v[0])
            prev_v = v

        self.assertGreater(peak_j1_speed, 2.5)
        self.assertIsNotNone(v_at_limit)
        self.assertLess(abs(float(arm._command_q[0]) - limit_j1), 1e-3)
        self.assertLess(abs(v_at_limit), 0.05)
        self.assertLess(abs(float(arm._command_velocity[0])), 1e-3)

        # Reverse sweep inward must pull J1 cleanly away from the limit.
        q_before_reverse = float(arm._command_q[0])
        for k in range(1, 61):
            t = (90 + k) * DT
            frac = max(0.0, 1.0 - k / 15.0)
            hand_d = arm._target.translation.T @ np.array([-0.45 * frac, 0.10 * frac, 0.0])
            arm.update_pose(hand_d, IDENTITY_QUAT, t)
            arm.tick(t)
            v = arm._command_velocity.copy()
            self.assertLessEqual(float(np.max(np.abs(v))), cfg["max_joint_velocity"] + 1e-9)
            self.assertLessEqual(float(np.max(np.abs(v - prev_v))) / DT, cfg["max_joint_acceleration"] + 1e-6)
            self.assertIsNone(arm._hold_reason)
            prev_v = v

        self.assertLess(float(arm._command_q[0]), q_before_reverse - 0.15)
        self.assert_tracking(arm)

    def test_upright_j5_zero_and_side_mount_world_rotation_alignment(self):
        legacy_signs = np.diag([1.0, -1.0, -1.0])
        rz_neg_90 = R.from_euler("z", -90.0, degrees=True).as_matrix()
        q_legacy_exact = np.array([0.0, -0.5, 0.0, -2.1, -np.pi / 2.0, 0.0, 0.0])
        q_legacy_157 = np.array([0.0, -0.5, 0.0, -2.1, -1.57, 0.0, 0.0])
        expected_world_axes = np.array([
            [1.0, 0.0, 0.0],
            [0.0, 0.0, -1.0],
            [0.0, 1.0, 0.0],
        ])

        for dual, arm_key in ((False, "right"), (True, "left")):
            sim = LiteArmTeleopSim(viewer="rviz", dual=dual, side=False, upright=True)
            self.sims.append(sim)
            arm = sim.arms()[arm_key]
            self.assertEqual(float(arm._home[4]), 0.0)
            np.testing.assert_allclose(
                arm._target.rotation_map, rz_neg_90 @ legacy_signs, atol=1e-15)
            ee_R_new = R.from_quat(arm._eef_pose()[1]).as_matrix()
            w_new = ee_R_new @ arm._target.rotation_map

            arm._set_q(q_legacy_exact)
            ee_R_old = R.from_quat(arm._eef_pose()[1]).as_matrix()
            w_old = ee_R_old @ legacy_signs
            # Wrist URDF rpy entries are rounded to 1.5708 (~1.1e-5 rad tilt across J6/J7/ee).
            np.testing.assert_allclose(w_new, w_old, atol=1e-4)
            np.testing.assert_allclose(w_new, expected_world_axes, atol=0.05)

            arm._set_q(q_legacy_157)
            ee_R_157 = R.from_quat(arm._eef_pose()[1]).as_matrix()
            np.testing.assert_allclose(w_new, ee_R_157 @ legacy_signs, atol=2e-3)

            arm._set_q(arm._home)
            arm.start([0.0, 0.0, 0.0], IDENTITY_QUAT, 0.0)
            for axis_idx in range(3):
                rotvec = np.zeros(3)
                rotvec[axis_idx] = 0.4
                hand_R = R.from_rotvec(rotvec).as_matrix()
                arm.update_pose([0.0, 0.0, 0.0], R.from_matrix(hand_R).as_quat(),
                                (axis_idx + 1) * DT)
                _, actual_raw_R = arm._target.raw_target()
                actual_world_delta = actual_raw_R @ ee_R_new.T
                expected_world_delta = w_old @ hand_R @ w_old.T
                diff = R.from_matrix(expected_world_delta @ actual_world_delta.T).magnitude()
                self.assertLess(diff, 1e-4)

        side_cases = (
            (False, ("left",)),
            (True, ("left", "right")),
        )
        expected_side_signs = {
            "left": np.array([1.0, -1.0, -1.0]),
            "right": np.array([-1.0, 1.0, -1.0]),
        }
        for dual, keys in side_cases:
            sim = LiteArmTeleopSim(viewer="rviz", dual=dual, side=(not dual), upright=False)
            self.sims.append(sim)
            for arm_key in keys:
                arm = sim.arms()[arm_key]
                signs = expected_side_signs[arm_key]
                np.testing.assert_array_equal(arm._axis_remap, np.eye(3))
                np.testing.assert_array_equal(arm._rot_signs, signs)
                ee_R = R.from_quat(arm._eef_pose()[1]).as_matrix()
                np.testing.assert_array_equal(
                    ee_R @ arm._target.rotation_map,
                    ee_R @ np.diag(signs),
                )

    def test_runtime_set_home_and_tcp_offset(self):
        # Single side -> q_home; changing home mid-homing must not alter in-flight target.
        side_sim = LiteArmTeleopSim(viewer="rviz", dual=False, side=True, upright=False)
        self.sims.append(side_sim)
        self.assertEqual(side_sim.mount(), "single_side")
        self.assertEqual(side_sim.home_key(), "q_home")
        arm = side_sim.arms()["left"]
        first_home = np.array([-1.0, 0.2, 0.0, -1.3, 0.0, 0.0, 0.0])
        side_sim.set_home(first_home)
        np.testing.assert_allclose(side_sim.active_home(), first_home)
        arm._set_q(np.array([-1.5, 0.5, 0.0, -1.7, 0.0, 0.0, 0.0]))
        self.assertTrue(side_sim.start_homing("left", now=0.0))

        # Mutating home mid-homing must only apply to the NEXT homing.
        second_home = np.array([-0.8, 0.4, 0.1, -1.1, 0.0, 0.2, 0.0])
        side_sim.set_home(second_home)
        arm.tick(now=arm._homing_duration + 0.1)
        self.assertFalse(arm.is_homing())
        np.testing.assert_allclose(arm._get_q(), first_home, atol=1e-6)

        # Next homing moves to second_home.
        self.assertTrue(side_sim.start_homing("left", now=10.0))
        arm.tick(now=10.0 + arm._homing_duration + 0.1)
        np.testing.assert_allclose(arm._get_q(), second_home, atol=1e-6)

        # TCP offset updates when idle and refuses while actively gripping.
        self.assertEqual(side_sim.set_tcp_offset([0.0, 0.0, 0.1627]), [0.0, 0.0, 0.1627])
        self.assertEqual(side_sim.tcp_offset(), [0.0, 0.0, 0.1627])
        np.testing.assert_allclose(arm._tcp_offset, [0.0, 0.0, 0.1627])
        arm.start([0.0, 0.0, 0.0], IDENTITY_QUAT, 20.0)
        with self.assertRaises(RuntimeError):
            side_sim.set_tcp_offset([0.0, 0.0, 0.2])
        np.testing.assert_allclose(arm._tcp_offset, [0.0, 0.0, 0.1627])
        arm.pause()
        self.assertEqual(side_sim.set_tcp_offset([0.0, 0.0, 0.0]), [0.0, 0.0, 0.0])

        # Single upright -> single_q_home.
        up_sim = LiteArmTeleopSim(viewer="rviz", dual=False, side=False, upright=True)
        self.sims.append(up_sim)
        self.assertEqual(up_sim.mount(), "single_upright")
        self.assertEqual(up_sim.home_key(), "single_q_home")
        up_home = [0.2, -0.4, 0.0, -1.8, 0.0, 0.1, 0.0]
        self.assertEqual(up_sim.set_home(up_home), up_home)
        np.testing.assert_allclose(up_sim.arms()["right"]._home, up_home)

        # Dual side mirrors right arm using mirror_signs.
        dual_sim = LiteArmTeleopSim(viewer="rviz", dual=True, side=True, upright=False)
        self.sims.append(dual_sim)
        self.assertEqual(dual_sim.mount(), "dual_side")
        self.assertEqual(dual_sim.home_key(), "q_home")
        dual_home = np.array([-1.2, 0.3, 0.2, -1.5, 0.1, 0.2, -0.1])
        dual_sim.set_home(dual_home)
        np.testing.assert_allclose(dual_sim.arms()["left"]._home, dual_home)
        np.testing.assert_allclose(
            dual_sim.arms()["right"]._home, dual_home * dual_sim._cfg.mirror_signs
        )

    def test_home_pose_joint_limit_validation(self):
        # Single arm: exact boundaries accepted; out-of-range rejected without mutation.
        side_sim = LiteArmTeleopSim(viewer="rviz", dual=False, side=True, upright=False)
        self.sims.append(side_sim)
        arm = side_sim.arms()["left"]
        lo, hi = side_sim.joint_limits()
        np.testing.assert_allclose(lo, arm._lower)
        np.testing.assert_allclose(hi, arm._upper)
        side_sim.set_home(lo)
        np.testing.assert_allclose(arm._home, lo)
        side_sim.set_home(hi)
        np.testing.assert_allclose(arm._home, hi)

        valid_home = np.array([-1.2, 0.4, 0.0, -1.5, 0.0, 0.0, 0.0])
        side_sim.set_home(valid_home)
        bad_home = valid_home.copy()
        bad_home[3] = hi[3] + 0.05
        with self.assertRaises(HomeOutOfRangeError) as ctx:
            side_sim.set_home(bad_home)
        msg = str(ctx.exception)
        self.assertIn("left", msg)
        self.assertIn("J4", msg)
        np.testing.assert_allclose(side_sim._cfg.q_home, valid_home)
        np.testing.assert_allclose(arm._home, valid_home)

        # Startup validation rejects out-of-range initial home.
        with self.assertRaises(HomeOutOfRangeError):
            bad_sim = LiteArmTeleopSim(
                viewer="rviz",
                dual=False,
                side=True,
                upright=False,
                sim_config=SimConfig(q_home=np.array([6.0, 0.0, 0.0, -1.5, 0.0, 0.0, 0.0])),
            )
            self.sims.append(bad_sim)

        # Hardware limits tightened after set_home(): start_homing() refuses without moving.
        tight_lo = arm._model_lower.copy()
        tight_hi = arm._model_upper.copy()
        tight_lo[0] = -0.5
        arm.set_hardware_limits(tight_lo, tight_hi)
        q_before = arm._get_q().copy()
        with self.assertRaises(HomeOutOfRangeError) as h_ctx:
            side_sim.start_homing("left", now=1.0)
        self.assertIn("J1", str(h_ctx.exception))
        self.assertFalse(arm.is_homing())
        np.testing.assert_allclose(arm._get_q(), q_before)

        # Dual arm: asymmetric right-arm limit rejects mirrored violation atomically.
        dual_sim = LiteArmTeleopSim(viewer="rviz", dual=True, side=True, upright=False)
        self.sims.append(dual_sim)
        left = dual_sim.arms()["left"]
        right = dual_sim.arms()["right"]
        r_lo = right._model_lower.copy()
        r_hi = right._model_upper.copy()
        # Right J1 upper limit 0.8 => mirrored left J1 lower limit becomes -0.8.
        r_hi[0] = 0.8
        right.set_hardware_limits(r_lo, r_hi)
        eff_lo, eff_hi = dual_sim.joint_limits()
        self.assertAlmostEqual(eff_lo[0], -0.8)
        self.assertAlmostEqual(eff_hi[0], float(left._upper[0]))

        prev_left = left._home.copy()
        prev_right = right._home.copy()
        prev_cfg = dual_sim._cfg.q_home.copy()
        mirrored_bad = np.array([-1.0, 0.5, 0.0, -1.6, 0.0, 0.0, 0.0])
        with self.assertRaises(HomeOutOfRangeError) as d_ctx:
            dual_sim.set_home(mirrored_bad)
        self.assertIn("right", str(d_ctx.exception))
        self.assertIn("J1", str(d_ctx.exception))
        np.testing.assert_allclose(dual_sim._cfg.q_home, prev_cfg)
        np.testing.assert_allclose(left._home, prev_left)
        np.testing.assert_allclose(right._home, prev_right)

        # All-arm start_homing validates every arm before starting any arm.
        left._set_q(np.array([-0.5, 0.4, 0.0, -1.6, 0.0, 0.0, 0.0]))
        with self.assertRaises(HomeOutOfRangeError):
            dual_sim.start_homing(now=2.0)
        self.assertFalse(left.is_homing())
        self.assertFalse(right.is_homing())


if __name__ == "__main__":
    unittest.main()
