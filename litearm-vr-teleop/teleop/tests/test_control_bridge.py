"""Control dispatch regression tests: no sockets, devices, or Bullet connection."""
import copy
import importlib.util
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

_SCRIPT = Path(__file__).resolve().parents[1] / "scripts" / "ws_echo_server.py"
_SPEC = importlib.util.spec_from_file_location("control_bridge_under_test", _SCRIPT)
_SERVER = importlib.util.module_from_spec(_SPEC)
_SPEC.loader.exec_module(_SERVER)


def frame(grip=True, timestamp=None, a_button=False, recenter=None, x=0.0):
    data = {"rightController": {
        "tracked": True, "gripActive": grip, "trigger": 0.0, "aButton": a_button,
        "position": {"x": x, "y": 0.0, "z": 0.0},
        "quaternion": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0}}}
    if timestamp is not None:
        data["timestamp"] = timestamp
    if recenter is not None:
        data["recenter"] = recenter
    return data


class FakeArm:
    def __init__(self):
        self._tuning = SimpleNamespace(tracking={"input_timeout": 0.25,
                                                  "feedback_timeout": 0.25})
        self._active = False
        self._homing = False
        self._hold_reason = None
        self.last_input = None
        self.measured = None
        self.hardware_limits = None
        self.limits_at_sync = None
        self.ticks = []

    def set_hardware_limits(self, lower, upper):
        self.hardware_limits = (list(lower), list(upper))

    def sync_measured(self, q):
        q = np.asarray(q, dtype=float)
        if q.shape != (7,) or not np.all(np.isfinite(q)):
            raise ValueError("invalid measured q")
        self.measured = q.copy()
        self.limits_at_sync = self.hardware_limits

    def suspend_tracking(self, now):
        pass

    def hold(self, reason):
        self._hold_reason = reason
        self._active = False
        self._homing = False

    def is_homing(self):
        return self._homing

    def tick(self, now, measured_q, applied_q=None):
        self.ticks.append((now, copy.deepcopy(measured_q), copy.deepcopy(applied_q)))
        if now - self.last_input > self._tuning.tracking["input_timeout"]:
            self.hold("input timeout")
        elif measured_q is not None:
            self.sync_measured(measured_q)


class FakeSim:
    def __init__(self):
        self.arm = FakeArm()
        self._tuning = self.arm._tuning
        self.starts = []
        self.pauses = []
        self.updates = []
        self.homings = []

    def arms(self):
        return {"right": self.arm}

    def start(self, side, pos, quat, now):
        self.starts.append((side, pos.copy(), quat.copy(), now))
        self.arm._active = True
        self.arm._homing = False
        self.arm.last_input = now

    def pause(self, side):
        self.pauses.append(side)
        self.arm._active = False

    def start_homing(self, side, now=None):
        self.homings.append((side, now))
        self.arm._active = False
        self.arm._homing = True
        self.arm.last_input = now

    def update_pose(self, side, pos, quat, now):
        self.updates.append((side, now))
        self.arm.last_input = now

    def get_joint_states(self):
        return ["joint%d" % i for i in range(7)], [0.1] * 7

    def go_home(self, *args):
        raise AssertionError("input must never automatically go home")


class FakeReal:
    def __init__(self):
        self.state = {"q": [0.2] * 7}
        self.starts = []
        self.holds = []
        self.commands = []
        self.velocities = []
        self.requests = []
        self.ready = True
        self.error = None

    def get_state(self, side, max_age):
        assert max_age == 0.25
        return copy.deepcopy(self.state)

    def request_state(self, side):
        self.requests.append(side)

    def is_started(self, side):
        return self.ready

    def command_error(self, side):
        return self.error

    def start(self, side):
        self.starts.append(side)

    def hold(self, side):
        self.holds.append(side)

    def send_q(self, side, q, dq=None):
        self.commands.append((side, list(q)))
        self.velocities.append((side, None if dq is None else list(dq)))

    def movej(self, *args):
        raise AssertionError("input must never automatically movej")


class ControlBridgeTest(unittest.TestCase):
    def setUp(self):
        self.now = 10.0
        self.clock = patch.object(_SERVER.time, "monotonic", side_effect=lambda: self.now)
        self.clock.start()
        self.addCleanup(self.clock.stop)
        self.sim, self.real = FakeSim(), FakeReal()
        self.bridge = _SERVER.TeleopBridge(self.sim, real_client=self.real)

    def feed(self, grip=True, timestamp=None):
        self.bridge.handle_frame(frame(grip, timestamp))
        if self.bridge._starting["right"] is not None and self.real.ready:
            # Complete the asynchronous handshake before exercising active control.
            self.bridge.tick(self.now)
            self.sim.arm.ticks.clear()
            self.real.commands.clear()
    def tick(self, dt=0.01):
        self.now += dt
        self.bridge.tick(self.now)

    def test_start_ack_required_before_anchor_or_command(self):
        self.real.ready = False
        self.bridge.handle_frame(frame())
        self.tick()
        self.assertEqual(self.sim.starts, [])
        self.assertEqual(self.real.commands, [])
        self.now += .1
        self.bridge.handle_frame(frame())
        self.real.ready = True
        self.tick()
        self.assertEqual(len(self.sim.starts), 1)
        self.assertEqual(len(self.real.commands), 1)

    def test_release_cancels_pending_start_even_if_ack_arrives_late(self):
        self.real.ready = False
        self.bridge.handle_frame(frame())
        self.bridge.handle_frame(frame(False))
        self.real.ready = True
        self.tick()
        self.assertEqual(self.sim.starts, [])
        self.assertEqual(self.real.commands, [])

    def test_ticks_continue_without_new_input_and_use_measured_feedback(self):
        self.feed()
        np.testing.assert_allclose(self.sim.arm.measured, [0.2] * 7)
        self.assertEqual(self.real.commands, [], "input does not execute IK/send q")
        self.real.state = {"q": [0.3] * 7}
        for _ in range(5):
            self.tick()
        self.assertEqual(len(self.sim.arm.ticks), 5)
        self.assertEqual(len(self.real.commands), 5)
        np.testing.assert_allclose(self.sim.arm.measured, [0.3] * 7)

    def test_downstream_applied_command_is_forwarded_to_execution_monitor(self):
        self.real.state = {"q": [0.2] * 7, "cmd_q": [0.25] * 7}
        self.feed()
        self.tick()
        self.assertEqual(self.sim.arm.ticks[-1][2], [0.25] * 7)

    def test_real_limits_applied_before_measurement_sync(self):
        limits = ([-1.5] * 7, [1.5] * 7)
        self.real.state.update(q_min=limits[0], q_max=limits[1])
        self.bridge.handle_frame(frame(grip=False, a_button=True))
        self.assertEqual(self.sim.arm.limits_at_sync, limits)
        self.assertEqual(len(self.sim.homings), 1)

        limits = ([-1.0] * 7, [1.0] * 7)
        self.real.state.update(q_min=limits[0], q_max=limits[1])
        self.feed()
        self.assertEqual(self.sim.arm.limits_at_sync, limits)
        self.assertEqual(len(self.sim.starts), 1)

    def test_incompatible_real_limits_hold_before_command(self):
        self.feed()
        self.real.state.update(q_min=[4.0] * 7, q_max=[5.0] * 7)
        with patch.object(self.sim.arm, "set_hardware_limits",
                          side_effect=ValueError("no intersection")):
            self.tick()
        self.assertIn("no intersection", self.sim.arm._hold_reason)
        self.assertEqual(self.real.commands, [])

    def test_real_homing_requires_fresh_feedback(self):
        self.real.state = None
        self.bridge.handle_frame(frame(grip=False, a_button=True))
        self.assertEqual(self.sim.homings, [])

        # The GUI can initiate homing directly on the sim after polling.
        self.sim.start_homing("right", self.now)
        self.tick()
        self.assertFalse(self.sim.arm.is_homing())
        self.assertEqual(self.real.commands, [])

    def test_bridge_homing_survives_a_missing_feedback_frame(self):
        self.feed()
        self.tick()
        self.bridge.handle_frame(frame(grip=True, a_button=True))
        self.assertEqual(len(self.sim.homings), 1)

        # A homing started from the A button already checked fresh feedback once;
        # a single missing feedback frame must not abort it (the arm used to need
        # a second press to get home).
        self.real.state = None
        self.tick()
        self.assertTrue(self.sim.arm.is_homing())

    def test_release_sends_no_extra_joint_command_and_regrip_never_homes(self):
        self.feed()
        self.tick()
        self.feed(False)
        count = len(self.real.commands)
        for _ in range(3):
            self.tick()
        self.assertEqual(len(self.real.commands), count)
        self.assertEqual(self.sim.pauses, ["right"])
        self.assertIn("right", self.real.holds)
        self.feed(True)  # rapid second press must not trigger old double-click home
        self.tick()
        self.assertEqual(len(self.sim.starts), 2)
        self.assertEqual(len(self.real.commands), 1)

    def test_fault_latches_until_observed_release_and_regrip(self):
        self.feed()
        self.bridge.handle_frame({"teleopInputFault": "queue_overflow"})
        for _ in range(3):
            self.feed()
            self.tick()
        self.assertTrue(self.bridge._blocked["right"])
        self.assertEqual(len(self.sim.starts), 1)
        self.assertEqual(self.real.commands, [])
        self.feed(False)
        self.tick()
        self.assertEqual(self.real.commands, [])
        self.feed(True)
        self.tick()
        self.assertEqual(len(self.sim.starts), 2)
        self.assertEqual(len(self.real.commands), 1)

    def test_a_button_triggers_smooth_homing_and_disengages(self):
        self.feed()
        self.tick()
        self.assertTrue(self.bridge._engaged["right"])
        self.bridge.handle_frame(frame(grip=True, a_button=True))
        self.assertEqual(len(self.sim.homings), 1)
        self.assertEqual(self.sim.homings[0][0], "right")
        self.assertFalse(self.bridge._engaged["right"])

    def test_input_timeout_translates_arm_hold_into_latched_real_hold(self):
        self.feed()
        self.tick(0.3)
        self.assertTrue(self.bridge._blocked["right"])
        self.assertEqual(self.real.commands, [])
        self.feed(True)
        self.tick()
        self.assertEqual(len(self.sim.starts), 1)
        self.assertEqual(self.real.commands, [])

    def test_missing_feedback_prevents_start_and_requires_regrip(self):
        self.real.state = None
        self.feed()
        self.assertEqual(self.sim.starts, [])
        self.real.state = {"q": [0.2] * 7}
        self.feed()
        self.assertEqual(self.sim.starts, [])
        self.feed(False)
        self.feed(True)
        self.assertEqual(len(self.sim.starts), 1)

    def test_feedback_expiry_and_invalid_feedback_stop_commands(self):
        for state in (None, {"q": [float("nan")] * 7}, {"q": [0.0]}):
            with self.subTest(state=state):
                self.setUp()
                self.feed()
                self.real.state = state
                self.tick()
                self.assertTrue(self.bridge._blocked["right"])
                self.assertEqual(self.real.commands, [])

    def test_source_reorder_does_not_refresh_timeout_or_release(self):
        self.feed(timestamp=100000)
        original_time = self.sim.arm.last_input
        self.now += 0.1
        self.feed(False, timestamp=99999)
        self.feed(False, timestamp=100000)
        self.assertEqual(self.sim.pauses, [])
        self.assertEqual(self.sim.arm.last_input, original_time)
        self.tick(0.2)
        self.assertTrue(self.bridge._blocked["right"])

    def test_stale_and_jumping_source_timestamps_hold(self):
        for delta_now, stamp in ((0.4, 100001), (0.01, 102000)):
            with self.subTest(stamp=stamp):
                self.setUp()
                self.feed(timestamp=100000)
                self.now += delta_now
                self.feed(timestamp=stamp)
                self.tick()
                self.assertTrue(self.bridge._blocked["right"])
                self.assertEqual(self.real.commands, [])

    def test_invalid_frames_hold_without_commands(self):
        invalid = [None, [], {}, {"rightController": None},
                   {"rightController": {"tracked": False}}]
        for field, value in (("position", None), ("quaternion", {}),
                             ("trigger", float("nan"))):
            data = frame()
            data["rightController"][field] = value
            invalid.append(data)
        for value in (float("nan"), "bad"):
            invalid.append(frame(timestamp=value))
        zero = frame()
        zero["rightController"]["quaternion"]["w"] = 0.0
        invalid.append(zero)
        for data in invalid:
            with self.subTest(data=data):
                self.setUp()
                self.feed()
                self.bridge.handle_frame(data)
                self.tick(self.bridge._sim._tuning.tracking["input_timeout"] + 0.02)
                self.assertTrue(self.bridge._blocked["right"])
                self.assertEqual(self.real.commands, [])

    def test_arm_hold_is_not_logged_twice_by_bridge(self):
        from unittest.mock import Mock
        self.feed()
        self.sim.arm.hold("输入超时")
        self.sim.arm.hold = Mock(wraps=self.sim.arm.hold)
        self.bridge.hold("right", "输入超时")
        self.sim.arm.hold.assert_not_called()
        self.assertTrue(self.bridge._blocked["right"])
        self.assertIn("right", self.real.holds)

    def test_disconnect_holds_and_resets_source_clock(self):
        self.feed(timestamp=100000)
        self.bridge.disconnect()
        self.tick()
        self.assertEqual(self.real.commands, [])
        self.assertIsNone(self.bridge._last_timestamp)
        self.feed(False, timestamp=10)
        self.feed(True, timestamp=11)
        self.tick()
        self.assertEqual(len(self.sim.starts), 2)

    def test_first_recenter_counter_is_a_baseline_not_an_event(self):
        # 首帧（或重连后的首帧）只记录基线；旧会话的计数器不产生保持。
        self.bridge.handle_frame(frame(True, recenter=7))
        self.bridge.tick(self.now)
        self.assertTrue(self.sim.arm._active)
        self.assertEqual(self.bridge._recenter_prev, 7)
        self.assertEqual(self.sim.pauses, [])

    def test_recenter_holds_discards_anchor_and_needs_a_fresh_grip(self):
        self.feed()  # grip pressed, anchored at x=0
        self.tick()
        self.assertTrue(self.sim.arm._active)
        self.assertEqual(len(self.sim.starts), 1)

        # 手势要求双手松开：这一帧同时带着新的坐标系和 grip=false。
        self.now += 0.01
        self.bridge.handle_frame(frame(grip=False, recenter=1, x=0.5))
        self.assertFalse(self.sim.arm._active)
        self.assertIn("right", self.sim.pauses)
        self.assertIn("right", self.real.holds)
        self.assertEqual(self.bridge._recenter_prev, 1)
        self.assertEqual(len(self.sim.starts), 1, "jump must not re-anchor by itself")

        # 同一个计数器重复到达不再保持。
        pauses = len(self.sim.pauses)
        self.now += 0.01
        self.bridge.handle_frame(frame(grip=False, recenter=1, x=0.5))
        self.assertEqual(len(self.sim.pauses), pauses)

        # 新的握持以重定位后的位姿锚定，而不是重定位前的缓存。
        self.now += 0.01
        self.bridge.handle_frame(frame(grip=True, recenter=1, x=0.5))
        self.bridge.tick(self.now)
        self.assertEqual(len(self.sim.starts), 2)
        self.assertAlmostEqual(float(self.sim.starts[-1][1][0]), 0.5)
        self.assertTrue(self.sim.arm._active)

    def test_recenter_counter_reset_also_requires_a_fresh_grip(self):
        # 头显客户端重启后计数器归零：同样是坐标系不连续。
        self.feed()
        self.bridge.handle_frame(frame(grip=True, recenter=5))  # baseline
        self.now += 0.01
        self.bridge.handle_frame(frame(grip=False, recenter=0, x=0.4))
        self.assertFalse(self.sim.arm._active)
        self.assertIn("right", self.real.holds)

    def test_invalid_recenter_field_is_ignored(self):
        self.feed()
        self.now += 0.01
        self.bridge.handle_frame(frame(grip=True, recenter=1.5))
        self.assertTrue(self.sim.arm._active)
        self.assertEqual(self.bridge._recenter_prev, None)

    def test_control_loop_drains_queued_zenoh_frames_before_tick(self):
        import asyncio
        import json
        from litearm_teleop.vr_source import ZenohFrameSource

        self.sim._cfg = SimpleNamespace(freq=60.0)
        source = ZenohFrameSource("litearm/v4/armA/vr_frame", queue_size=8)
        state = {"n": 0}
        self.bridge.set_input_drain(
            lambda: [_SERVER._handle_raw(self.bridge, raw, state)
                     for raw in source.drain()]
        )

        # Complete start handshake first.
        self.feed()
        self.assertTrue(self.bridge._engaged["right"])

        # Enqueue two coalesced pose frames and a timestamp advance directly into
        # ZenohFrameSource before _control_loop ticks once, advancing monotonic
        # clock inside drain so started >= frame arrival time is verified.
        class _Sample:
            def __init__(self, payload):
                self.payload = payload

        source._on_sample(_Sample(json.dumps(frame(grip=True, x=0.12)).encode("utf-8")))
        source._on_sample(_Sample(json.dumps(frame(grip=True, x=0.18)).encode("utf-8")))

        orig_handle = self.bridge.handle_frame
        order = []

        def tracked_handle(data):
            self.now += 0.0005
            order.append(("frame", data["rightController"]["position"]["x"], self.now))
            return orig_handle(data)

        orig_tick = self.bridge.tick

        def tracked_tick(now=None):
            order.append(("tick", None, now))
            return orig_tick(now)

        self.bridge.handle_frame = tracked_handle
        self.bridge.tick = tracked_tick

        with patch.object(_SERVER.asyncio, "sleep", side_effect=asyncio.CancelledError):
            try:
                asyncio.run(_SERVER._control_loop(self.bridge))
            except asyncio.CancelledError:
                pass

        self.assertEqual([item[0] for item in order], ["frame", "frame", "tick"])
        self.assertEqual([item[1] for item in order[:2]], [0.12, 0.18])
        self.assertGreaterEqual(order[2][2], order[1][2])

    def test_forwards_command_velocity_and_keepalive_zeros_dq(self):
        # Complete start handshake and set active command velocity on FakeArm.
        self.feed()
        self.assertTrue(self.bridge._engaged["right"])
        expected_vel = [0.1, -0.2, 0.3, -0.4, 0.5, -0.6, 0.7]
        self.sim.arm._command_velocity = np.array(expected_vel, dtype=float)
        self.tick()
        self.assertEqual(self.real.commands[-1], ("right", [0.1] * 7))
        self.assertEqual(self.real.velocities[-1], ("right", expected_vel))

        # Legacy 2-argument send_q stubs keep working without error.
        legacy_calls = []

        class _LegacyReal:
            def send_q(self, side, q):
                legacy_calls.append((side, list(q)))

        orig_real = self.bridge._real
        self.bridge._real = _LegacyReal()
        try:
            self.bridge._send_real([0.2] * 7)
        finally:
            self.bridge._real = orig_real
        self.assertEqual(legacy_calls, [("right", [0.2] * 7)])

        # Verify RealArmClient wire JSON includes finite dq, omits dq when None/invalid,
        # and sends dq=[0.0]*7 on control-loop stall keepalive packets.
        import json as _json
        import threading as _threading
        import time as _time

        client_path = Path(__file__).resolve().parents[1] / "scripts" / "real_arm_client.py"
        spec = importlib.util.spec_from_file_location("real_arm_client_dq_test", client_path)
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)

        sent_msgs = []
        client = mod.RealArmClient.__new__(mod.RealArmClient)
        client._joint_pub = None
        client._arm_id = "armA"
        client._cmd_seq = {"left": 0, "right": 0}
        client._lock = _threading.Lock()
        client._send_hz = 100.0
        client._last_send = {"left": 0.0, "right": 0.0}
        client._last_q = {"left": None, "right": None}
        client._last_q_time = {"left": 0.0, "right": 0.0}
        client._holding = {"left": False, "right": False}
        client._started = {"left": False, "right": True}
        client._command_error = {"left": None, "right": None}
        client._request_seq = 0
        client._last_request = {"left": 0.0, "right": 0.0}
        client._pending = {"left": {}, "right": {}}
        client._stop = _threading.Event()
        client._state_requests = {"left": _threading.Event(), "right": _threading.Event()}
        client._connect = lambda _side: object()
        client._drop = lambda _side, _sock: None
        client._send = lambda _side, msg: (sent_msgs.append(_json.loads(_json.dumps(msg))), True)[1]

        client.send_q("right", [0.1] * 7, expected_vel)
        self.assertEqual(sent_msgs[-1]["dq"], expected_vel)

        client._last_send["right"] = 0.0
        client.send_q("right", [0.2] * 7, None)
        self.assertNotIn("dq", sent_msgs[-1])

        client._last_send["right"] = 0.0
        client.send_q("right", [0.3] * 7, [float("nan")] * 7)
        self.assertNotIn("dq", sent_msgs[-1])

        # Trigger one stall-keepalive pass in _request_loop.
        client._last_q["right"] = [0.3] * 7
        client._last_q_time["right"] = _time.time() - 0.1
        orig_send = client._send

        def stop_after_keepalive(side, msg):
            ok = orig_send(side, msg)
            if msg.get("keepalive"):
                client._stop.set()
            return ok

        client._send = stop_after_keepalive
        client._state_requests["right"].set()
        client._request_loop("right")
        keepalives = [m for m in sent_msgs if m.get("keepalive")]
        self.assertEqual(len(keepalives), 1)
        self.assertEqual(keepalives[0]["dq"], [0.0] * 7)

    def test_handle_runtime_command(self):
        state = {"home": [0.0] * 7, "tcp": [0.0, 0.0, 0.0], "busy": False}
        q_min = [-2.0, -1.5, -2.0, -2.5, -2.0, -1.5, -1.5]
        q_max = [2.0, 1.5, 2.0, 0.0, 2.0, 1.5, 1.5]
        self.sim.mount = lambda: "single_upright"
        self.sim.home_key = lambda: "single_q_home"
        self.sim.active_home = lambda: list(state["home"])
        self.sim.tcp_offset = lambda: list(state["tcp"])
        self.sim.joint_limits = lambda: (list(q_min), list(q_max))

        def _set_home(q):
            if len(q) != 7:
                raise ValueError("need 7")
            for idx, (val, lo, hi) in enumerate(zip(q, q_min, q_max), start=1):
                if val < lo or val > hi:
                    raise _SERVER.HomeOutOfRangeError(f"right J{idx}={val} out of [{lo}, {hi}]")
            state["home"] = [float(v) for v in q]
            return list(state["home"])

        def _set_tcp(off):
            if state["busy"]:
                raise RuntimeError("busy")
            if len(off) != 3:
                raise ValueError("need 3")
            state["tcp"] = [float(v) for v in off]
            return list(state["tcp"])

        self.sim.set_home = _set_home
        self.sim.set_tcp_offset = _set_tcp

        got = self.bridge.handle_runtime_command({"action": "get_state"})
        self.assertTrue(got["ok"])
        self.assertEqual(got["mount"], "single_upright")
        self.assertEqual(got["home_key"], "single_q_home")
        self.assertEqual(got["tcp_offset"], [0.0, 0.0, 0.0])
        self.assertEqual(got["q_min"], q_min)
        self.assertEqual(got["q_max"], q_max)

        res_home = self.bridge.handle_runtime_command(
            {
                "action": "set_home",
                "mount": "single_upright",
                "home_key": "single_q_home",
                "home_pose": [0.1, 0.2, 0.3, -1.2, 0.0, 0.1, 0.0],
            }
        )
        self.assertTrue(res_home["ok"])
        self.assertEqual(res_home["mount"], "single_upright")
        self.assertEqual(res_home["home_key"], "single_q_home")
        self.assertEqual(res_home["home_pose"], [0.1, 0.2, 0.3, -1.2, 0.0, 0.1, 0.0])

        oor_home = self.bridge.handle_runtime_command(
            {
                "action": "set_home",
                "mount": "single_upright",
                "home_pose": [0.1, 0.2, 0.3, 0.5, 0.0, 0.1, 0.0],
            }
        )
        self.assertFalse(oor_home["ok"])
        self.assertEqual(oor_home["code"], "OutOfRange")
        self.assertIn("J4", oor_home["error"])
        self.assertEqual(state["home"], [0.1, 0.2, 0.3, -1.2, 0.0, 0.1, 0.0])

        bad_mount = self.bridge.handle_runtime_command(
            {
                "action": "set_home",
                "mount": "single_side",
                "home_pose": [0.9] * 7,
            }
        )
        self.assertFalse(bad_mount["ok"])
        self.assertEqual(bad_mount["code"], "MountMismatch")
        self.assertEqual(state["home"], [0.1, 0.2, 0.3, -1.2, 0.0, 0.1, 0.0])

        bad_key = self.bridge.handle_runtime_command(
            {
                "action": "set_home",
                "home_key": "q_home",
                "home_pose": [0.9] * 7,
            }
        )
        self.assertFalse(bad_key["ok"])
        self.assertEqual(bad_key["code"], "MountMismatch")
        self.assertEqual(state["home"], [0.1, 0.2, 0.3, -1.2, 0.0, 0.1, 0.0])

        unknown_mount = self.bridge.handle_runtime_command(
            {
                "action": "set_home",
                "mount": "bogus",
                "home_pose": [0.9] * 7,
            }
        )
        self.assertFalse(unknown_mount["ok"])
        self.assertEqual(unknown_mount["code"], "BadRequest")

        unknown_key = self.bridge.handle_runtime_command(
            {
                "action": "set_home",
                "home_key": "bogus",
                "home_pose": [0.9] * 7,
            }
        )
        self.assertFalse(unknown_key["ok"])
        self.assertEqual(unknown_key["code"], "BadRequest")

        bad_home = self.bridge.handle_runtime_command(
            {"action": "set_home", "home_pose": [0.1, 0.2]}
        )
        self.assertFalse(bad_home["ok"])
        self.assertEqual(bad_home["code"], "BadRequest")

        res_tcp = self.bridge.handle_runtime_command(
            {"action": "set_tcp_offset", "tcp_offset": [0.0, 0.0, 0.1627]}
        )
        self.assertTrue(res_tcp["ok"])
        self.assertEqual(res_tcp["tcp_offset"], [0.0, 0.0, 0.1627])

        state["busy"] = True
        busy_tcp = self.bridge.handle_runtime_command(
            {"action": "set_tcp_offset", "tcp_offset": [0.0, 0.0, 0.2]}
        )
        self.assertFalse(busy_tcp["ok"])
        self.assertEqual(busy_tcp["code"], "Busy")

        self.assertEqual(
            self.bridge.handle_runtime_command("bad")["code"], "BadRequest"
        )
        self.assertEqual(
            self.bridge.handle_runtime_command({"action": "nope"})["code"], "UnknownAction"
        )

    def test_a_button_out_of_range_holds_without_clearing_block(self):
        def _fail_homing(side, now=None):
            raise _SERVER.HomeOutOfRangeError("right J4=0.5 rad 不在允许范围 [-2.5, 0.0]")

        self.sim.start_homing = _fail_homing
        self.bridge.handle_frame(frame(grip=False, a_button=True))
        self.assertTrue(self.bridge._blocked["right"])
        self.assertFalse(self.bridge._homing_by_bridge["right"])
        self.assertIn("home 超限", self.sim.arm._hold_reason or "")


if __name__ == "__main__":
    unittest.main()
