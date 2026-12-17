import unittest
from measured_state import SequenceFreshness, response, sdk_response


class Arm:
    def __init__(self, state):
        self.state = state

    def get_state(self):
        return self.state


class MeasuredStateTests(unittest.TestCase):
    def test_sequence_must_advance_and_expires(self):
        fresh = SequenceFreshness()
        self.assertIsNone(fresh.age(1, 10.0))
        self.assertIsNone(fresh.age(1, 10.05))
        self.assertAlmostEqual(fresh.age(2, 10.10), 0.05)
        self.assertAlmostEqual(fresh.age(2, 10.30), 0.25)
        self.assertIsNone(fresh.age(3, 11.0))  # long gap cannot prove freshness
        self.assertAlmostEqual(fresh.age(4, 11.05), 0.05)

    def test_reply_validation(self):
        self.assertFalse(response(1, [0]*7, 0.3, True)["valid"])
        self.assertFalse(response(1, [float('nan')]*7, 0, True)["valid"])
        self.assertEqual(response(42, [0]*7, 0.01, True)["request_id"], 42)

    def test_sdk_requires_all_measured_joints_fresh(self):
        state = {"q": [0]*7, "fault": [], "feedback": {
            "joints": [{"fresh": True, "age_s": 0.01} for _ in range(7)]}}
        self.assertTrue(sdk_response(Arm(state), 1)["valid"])
        state["feedback"]["joints"][3]["fresh"] = False
        self.assertFalse(sdk_response(Arm(state), 1)["valid"])
        self.assertFalse(sdk_response(Arm({"q": [0]*7}), 1)["valid"])

# Load the actual server class without importing optional hardware SDKs.
import ast
import math
from pathlib import Path
import threading
import time
from types import SimpleNamespace
from unittest.mock import Mock


def server_class(filename, **dependencies):
    tree = ast.parse((Path(__file__).parent / filename).read_text())
    node = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == "ArmFollowServer")
    namespace = {"sdk_response": sdk_response, "LiteArmError": RuntimeError,
                 "math": math, "threading": threading, "time": time, **dependencies}
    exec(compile(ast.Module(body=[node], type_ignores=[]), filename, "exec"), namespace)
    return namespace["ArmFollowServer"]


class HoldTests(unittest.TestCase):
    def test_stm32_state_reports_post_slew_command(self):
        cls = server_class("arm_follow_server_stm32.py")
        server = cls.__new__(cls)
        server._lock = threading.Lock()
        server._arm = Mock()
        server._arm.measured_state.return_value = {
            "ok": True, "cmd": "state", "request_id": 7,
            "valid": True, "q": [0.1]*7, "age_s": 0.01}
        server._q_cmd = [0.2]*7
        server._q_min, server._q_max = [-2.0]*7, [2.0]*7

        reply = server.handle({"cmd": "state", "request_id": 7})

        self.assertEqual(reply["q"], [0.1]*7)
        self.assertEqual(reply["cmd_q"], [0.2]*7)
        self.assertEqual(reply["q_min"], [-2.0]*7)
        self.assertEqual(reply["q_max"], [2.0]*7)
        reply["cmd_q"][0] = 99
        reply["q_min"][0] = 99
        self.assertEqual(server._q_cmd[0], 0.2)
        self.assertEqual(server._q_min[0], -2.0)

    def test_stm32_uses_intersection_of_configured_and_firmware_limits(self):
        cls = server_class("arm_follow_server_stm32.py")
        server = cls.__new__(cls)
        server._q_min, server._q_max = [-2.0]*7, [2.0]*7
        server._arm = Mock()
        server._arm.get_joint_limits.return_value = ([-3.0]*6 + [-1.5], [1.5]*7)

        server._apply_firmware_limits()

        self.assertEqual(server._q_min, [-2.0]*6 + [-1.5])
        self.assertEqual(server._q_max, [1.5]*7)

    def test_sdk_state_reports_resolved_motor_limits(self):
        arm = Mock()
        arm.config_info = {"data": {"motors": {
            f"joint{i}": {"limits": {"q_min": -0.25*i, "q_max": 0.25*i}}
            for i in range(1, 8)
        }}}
        arm.get_state.return_value = {"q": [0.1]*7, "feedback": {
            "joints": [{"fresh": True, "age_s": 0.01} for _ in range(7)]}}
        cls = server_class("arm_follow_server_sdk.py", Arm=Mock(return_value=arm),
                           ArmState=SimpleNamespace(DISCONNECTED="disconnected"))
        server = cls(config="test.yaml")

        reply = server.handle({"cmd": "state", "request_id": 7})

        self.assertTrue(reply["valid"])
        self.assertEqual(reply["q_min"], [-0.25*i for i in range(1, 8)])
        self.assertEqual(reply["q_max"], [0.25*i for i in range(1, 8)])

    def test_stm32_hold_preserves_stream_and_drops_far_target(self):
        cls = server_class("arm_follow_server_stm32.py")
        for valid in (True, False):
            server = cls.__new__(cls)
            server._lock = threading.Lock()
            server._arm = Mock()
            server._arm.measured_state.return_value = {
                "valid": valid, "q": [0.1]*7 if valid else None}
            server._q_cmd = [0.2]*7
            server._last_target = [2]*7
            server._following = True
            server._mode = "jf"
            server._kp, server._kd = [50]*7, [2]*7
            reply = server.handle({"cmd": "hold"})
            expected = [0.1]*7 if valid else [0.2]*7
            self.assertTrue(reply["ok"])
            self.assertEqual(server._q_cmd, expected)
            self.assertIsNone(server._last_target)
            self.assertEqual(server._dq_cmd, [0]*7)
            server._arm.joint_follow_stream.assert_called_once_with(
                expected, [0]*7, [50]*7, [2]*7)
            server._arm.measured_state.return_value = {"valid": True, "q": [0.5]*7}
            server.handle({"cmd": "hold"})
            self.assertEqual(server._q_cmd, expected, "hold keepalive must not re-anchor")
            server._arm.movej.assert_not_called()
            server._arm.enable.assert_not_called()

    def test_sdk_hold_keeps_loop_running(self):
        cls = server_class("arm_follow_server_sdk.py")
        server = cls.__new__(cls)
        server._lock = threading.RLock()
        server._arm = Mock()
        server._arm.get_state.return_value = {"q": [0.1]*7, "feedback": {
            "joints": [{"fresh": True, "age_s": 0.01} for _ in range(7)]}}
        server._q_target = [2]*7
        server._following = True
        self.assertTrue(server.handle({"cmd": "hold"})["ok"])
        self.assertEqual(server._q_target, [0.1]*7)
        self.assertTrue(server._following)
        server._arm.request_stop.assert_not_called()
        server._holding = False
        server._arm.get_state.return_value = {"q": [2]*7}
        server.handle({"cmd": "hold"})
        self.assertIsNone(server._q_target)

    def test_stm32_hold_error_does_not_deadlock_and_keeps_serving_requests(self):
        class TransportTimeoutError(RuntimeError):
            """Simulates a LiteArmError subclass such as TransportError / MotionTimeoutError."""

        cls = server_class("arm_follow_server_stm32.py", LiteArmError= RuntimeError)
        stream_methods = {
            "js": "move_js_stream",
            "jf": "joint_follow_stream",
            "j": "move_j_stream",
            "mit": "send_mit_all",
        }
        for mode, method_name in stream_methods.items():
            for lock_factory in (threading.RLock, threading.Lock):
                server = cls.__new__(cls)
                server._lock = lock_factory()
                server._arm = Mock()
                server._arm.measured_state.return_value = {
                    "ok": True, "cmd": "state", "request_id": 1,
                    "valid": True, "q": [0.15]*7, "age_s": 0.01,
                }
                server._arm.get_state.return_value = {
                    "seq": 2, "mode": 3, "mode_name": "MOVE_JS",
                    "flags": [], "n": 7, "enabled": True, "joint_fault": 0,
                    "joints": [(0.15, 0.0, 0.0, 30.0, 31.0, 0)] * 7,
                }
                server._arm.get_q.return_value = [0.15]*7
                server._arm.home.return_value = True
                getattr(server._arm, method_name).side_effect = TransportTimeoutError(
                    f"{mode} ACK timeout"
                )
                server._joint_pub = Mock()
                server._arm_name = "left"
                server._arm_id = "armA"
                server._port = "/dev/ttyACM0"
                server._q_min, server._q_max = [-2.0]*7, [2.0]*7
                server._q_cmd = [0.1]*7
                server._dq_cmd = [0.0]*7
                server._anchor = [0.1]*7
                server._last_target = [0.2]*7
                server._following = True
                server._holding = False
                server._mode = mode
                server._sp = 0.5
                server._kp, server._kd = [50.0]*7, [2.0]*7

                result_box = {}

                def run_hold():
                    result_box["hold"] = server.handle({"cmd": "hold"})

                t = threading.Thread(target=run_hold, daemon=True)
                t.start()
                t.join(timeout=1.0)
                self.assertFalse(
                    t.is_alive(),
                    f"hold error path deadlocked in mode={mode} with {lock_factory.__name__}",
                )
                self.assertEqual(
                    result_box["hold"],
                    {"ok": False, "cmd": "hold", "error": f"{mode} ACK timeout"},
                )
                server._joint_pub.publish.assert_called_once()
                _, kwargs = server._joint_pub.publish.call_args
                self.assertFalse(kwargs["valid"])
                self.assertEqual(kwargs["state"], "send_failed")

                # Subsequent ping / state / stop / home requests on other threads must respond immediately.
                follow_up = {}

                def run_follow_ups():
                    follow_up["ping"] = server.handle({"cmd": "ping"})
                    follow_up["state"] = server.handle({"cmd": "state", "request_id": 2})
                    follow_up["stop"] = server.handle({"cmd": "stop"})
                    follow_up["home"] = server.handle({"cmd": "home"})

                t2 = threading.Thread(target=run_follow_ups, daemon=True)
                t2.start()
                t2.join(timeout=1.0)
                self.assertFalse(t2.is_alive(), "subsequent requests blocked on self._lock")
                self.assertTrue(follow_up["ping"]["ok"])
                self.assertTrue(follow_up["state"]["valid"])
                self.assertTrue(follow_up["stop"]["ok"])
                self.assertTrue(follow_up["home"]["ok"])

    def test_no_self_lock_reentry_in_follow_servers(self):
        for filename in ("arm_follow_server_stm32.py", "arm_follow_server_sdk.py"):
            tree = ast.parse((Path(__file__).parent / filename).read_text(encoding="utf-8"))
            cls_node = next(
                n for n in tree.body
                if isinstance(n, ast.ClassDef) and n.name == "ArmFollowServer"
            )
            methods = {
                n.name: n for n in cls_node.body if isinstance(n, ast.FunctionDef)
            }
            locks_self = set()
            for name, mnode in methods.items():
                for sub in ast.walk(mnode):
                    if isinstance(sub, ast.With) and any(
                        ast.unparse(it.context_expr) == "self._lock"
                        for it in sub.items
                    ):
                        locks_self.add(name)
            reentries = []
            for name, mnode in methods.items():
                for sub in ast.walk(mnode):
                    if not isinstance(sub, ast.With):
                        continue
                    if not any(
                        ast.unparse(it.context_expr) == "self._lock"
                        for it in sub.items
                    ):
                        continue
                    for inner in ast.walk(sub):
                        if (
                            isinstance(inner, ast.Call)
                            and isinstance(inner.func, ast.Attribute)
                            and isinstance(inner.func.value, ast.Name)
                            and inner.func.value.id == "self"
                            and inner.func.attr in locks_self
                        ):
                            reentries.append(
                                f"{filename}:{inner.lineno} {name} -> self.{inner.func.attr}()"
                            )
            self.assertEqual(reentries, [])


if __name__ == "__main__":
    unittest.main()
