#!/usr/bin/env python3
"""手柄遥操服务（单进程，单/双臂）。数据源二选一：

  --source zenoh（**出厂**）  订阅中间层 zenoh 的 `litearm/v4/{arm}/vr_frame`，
                              帧由 litearm-vr-bridge 从 8765 转发过来（桥的
                              话题约定见其 `src/litearm_vr_bridge/protocol.py`）。
  --source ws                 自建 WS 监听（`--host/--port`），头显/浏览器直连本机。

两条路收到的都是**同一种帧**，之后完全同构：解析 → litearm_teleop.teleop_sim
的 pybullet 遥操仿真（同进程内 import，无别的中间层）。

数据格式（每一帧是一条 JSON 文本）：
  {
    "leftController":  { position{x,y,z}, quaternion{x,y,z,w}, rotation{x,y,z},
                          gripActive, trigger, tracked },
    "rightController": { ...同上... },
    "timestamp": 1787641468151   # 毫秒
  }

遥操语义（gripActive 边沿驱动，左右手各自独立）：
  - gripActive 上升沿 → start（按实测构型锚定，记录当前手柄/TCP 固定锚点）
  - gripActive 下降沿 → hold（暂停追踪、撤回并清保活，松开不切模式）
  - A 键上升沿 → 平滑回零（仅显式按键触发，grip 从不自动回 home）
  - position/quaternion 为固定握持锚点的绝对位姿输入
  - 顶层 recenter 计数器变化 → 保持当前位姿、丢弃锚点与缓存样本，等重新握持
  - 末端执行器（夹爪/灵巧手/自定义插件）已解耦至独立节点 `scripts/effector_node.py`
    直接订阅 `litearm/v4/{arm}/vr_frame`；本进程仅在启动时按设备预设解析 `tcp_offset`

用法:
  python scripts/ws_echo_server.py [--source zenoh|ws] [--host 0.0.0.0] [--port 8765]
      [--arm-id armA] [--zenoh-mode client|peer|router]
      [--zenoh-connect tcp/127.0.0.1:7447] [--zenoh-listen tcp/0.0.0.0:7447]
      [--dual] [--upright] [--side] [--viewer gui|rviz|none] [--ik pybullet|pin|exact]
      [--tcp-offset X Y Z]
      [--real] [--effector none|gripper|hand|<profile> | --gripper | --hand]
"""
import argparse
import asyncio
import json
import os
import sys
import time

import numpy as np
import websockets

from litearm_teleop.config import DEFAULT_PATH, get, load, set_path
from litearm_teleop.effector_node import (EffectorConfigError,
                                          resolve_effector_selection)
from litearm_teleop.joint_stream import (AsyncJointPublisher, STREAM_IK,
                                         STREAM_SIM_COMMAND, STREAM_SIM_CURRENT,
                                         joints_topic)
from litearm_teleop.teleop_sim import (DEFAULT_TCP_OFFSET, HomeOutOfRangeError,
                                       LiteArmTeleopSim, sim_config_from_config,
                                       tuning_from_config)
from litearm_teleop.vr_source import (DEFAULT_ARM_ID, DEFAULT_SOURCE,
                                      DEFAULT_ZENOH_CONNECT, DEFAULT_ZENOH_LISTEN,
                                      DEFAULT_ZENOH_MODE, ZenohFrameSource,
                                      frame_topic, teleop_rpc_topic)

# ROS2 发布（可选；--no-ros 或环境无 rclpy 时禁用）
try:
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    from ros_joint_state import JointStatePublisher
    _HAS_ROS = True
except Exception:
    _HAS_ROS = False


# 客户端 controller 字段名 → 遥操 side（左手→left 臂，右手→right 臂）
HAND_TO_SIDE = {"leftController": "left", "rightController": "right"}
# 构型名 → 对应的 teleop.yaml home 配置键
MOUNT_HOME_KEYS = {
    "single_side": "q_home",
    "single_upright": "single_q_home",
    "dual_side": "q_home",
    "dual_upright": "single_q_home",
}

# 兼容配置键（实际 trigger 边沿状态机已迁至独立 effector_node.py）
TRIGGER_THRESHOLD = 0.5
DEBOUNCE_S = 0.05
MIN_CLOSE_S = 0.5
DOUBLE_CLICK_S = 0.35

# zenoh 收帧事件循环轮询超时（秒）：用于释放协程并检查退出
RECV_TIMEOUT_S = 0.5


def _parse_controller(c):
    """单个 controller 对象 → (pos[3], quat_xyzw[4], gripActive, trigger, a_button)。"""
    pos = np.array([c["position"]["x"], c["position"]["y"], c["position"]["z"]])
    quat = np.array([c["quaternion"]["x"], c["quaternion"]["y"],
                     c["quaternion"]["z"], c["quaternion"]["w"]])
    grip = bool(c.get("gripActive", False))
    trigger = float(c.get("trigger", 0.0))
    a_btn = bool(c.get("aButton") or c.get("a_button") or c.get("ax_button")
                 or c.get("buttonA") or c.get("a", False))
    return pos, quat, grip, trigger, a_btn


class TeleopBridge:
    """VR 手柄帧 → teleop_sim 七轴遥操语义（左右手各自独立，不含末端执行器控制）。

    维护每只手的 gripActive 上一状态，检测上升/下降沿，
    映射为对应臂的 start / pause，然后通过 update_pose + tick 驱动固定锚点跟踪。
    """

    def __init__(self, sim, ros_pub=None, real_client=None,
                 joint_pub=None, input_drain=None, **_legacy_kwargs):
        self._sim = sim
        self._ros_pub = ros_pub
        self._real = real_client
        self._joint_pub = joint_pub
        self._input_drain = input_drain
        self._last_idle_cmd_pub = {"left": -1e9, "right": -1e9}
        self._grip_prev = {"left": False, "right": False}
        self._a_prev = {"left": False, "right": False}
        self._blocked = {"left": False, "right": False}
        self._engaged = {"left": False, "right": False}
        self._starting = {"left": None, "right": None}
        self._last_seen = {"left": None, "right": None}
        self._last_pose = {}
        self._tracking_missing = {"left": False, "right": False}
        self._homing_started = {"left": False, "right": False}
        self._homing_by_bridge = {"left": False, "right": False}
        self._warned_missing_limits = set()
        self._last_timestamp = None
        self._timestamp_origin = None
        self._arrival_origin = None
        self._last_frame = None
        self._last_headset_ts_ms = None
        # Header recenter counter of the last accepted frame. None until the first
        # frame; a change is a tracking-space discontinuity, not hand motion.
        self._recenter_prev = None

    def set_input_drain(self, drain_fn):
        """注册主线程非阻塞输入排空钩子，在每个控制拍前同步摄取已入队的帧。"""
        self._input_drain = drain_fn

    def drain_input(self):
        """在采样控制时刻与执行 tick 前同步排空待处理输入帧，消除异步唤醒跨拍抖动。"""
        if self._input_drain is not None:
            self._input_drain()

    def _check_tracking_lost(self, side, arm, now):
        if (self._tracking_missing[side] and self._last_seen[side] is not None
                and now - self._last_seen[side] > arm._tuning.tracking["input_timeout"]
                and (self._engaged[side] or self._starting[side] is not None)):
            self.hold(side, "手柄追踪持续丢失")

    def hold(self, side, reason):
        arm = self._sim.arms()[side]
        was_engaged = (self._engaged[side] or self._starting[side] is not None
                       or self._homing_started[side])
        self._starting[side] = None
        self._homing_started[side] = False
        self._homing_by_bridge[side] = False
        newly_blocked = not self._blocked[side]
        homing = getattr(arm, "is_homing", lambda: False)()
        if homing or (newly_blocked and (arm._active or arm._hold_reason != reason)):
            arm.hold(reason)
        self._blocked[side] = True
        self._engaged[side] = False
        if self._real is not None and (was_engaged or homing or newly_blocked):
            self._real.hold(side)

    def input_fault(self, reason):
        for side in self._sim.arms():
            self.hold(side, reason)

    @staticmethod
    def _parse_recenter(value):
        """`recenter` 帧头 → int；缺失或形状不对时返回 None（按旧帧处理）。"""
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            return None
        number = float(value)
        if not np.isfinite(number) or not number.is_integer():
            return None
        return int(number)

    def _recenter_received(self, count):
        """头显换了坐标系：保持当前位姿，丢弃锚点/缓存样本，等重新握持。"""
        reason = "头显重定位：需松开并重新按 grip"
        for side in self._sim.arms():
            self.hold(side, reason)
            # hold() 在臂已经处于同一保持态时不会再调 arm.hold()；再 pause 一次，
            # 保证锚点、_pending_hand 和 _last_hand 一定被丢弃（FakeSim 也实现 pause）。
            self._sim.pause(side)
        print("[遥操] 收到重定位 #%d：已丢弃握持锚点，等待重新握持" % count,
              flush=True)

    def disconnect(self):
        self.input_fault("输入连接断开")
        self._last_timestamp = None
        self._timestamp_origin = None
        self._arrival_origin = None
        self._last_frame = None
        self._last_headset_ts_ms = None
        self._recenter_prev = None

    def handle_runtime_command(self, request):
        """运行态热更新入口（主事件循环线程调用，避免 PyBullet 跨线程竞争）。"""
        if not isinstance(request, dict):
            return {"ok": False, "code": "BadRequest", "error": "运行态请求必须是 JSON 对象"}
        action = str(request.get("action") or "").strip()
        if action == "get_state":
            state = {"ok": True}
            if hasattr(self._sim, "mount"):
                state["mount"] = self._sim.mount()
            if hasattr(self._sim, "home_key"):
                state["home_key"] = self._sim.home_key()
            if hasattr(self._sim, "active_home"):
                state["home_pose"] = self._sim.active_home()
            if hasattr(self._sim, "tcp_offset"):
                state["tcp_offset"] = self._sim.tcp_offset()
            if hasattr(self._sim, "joint_limits"):
                limits = self._sim.joint_limits()
                if limits is not None:
                    state["q_min"], state["q_max"] = limits
            return state
        if action == "set_home":
            raw = request.get("home_pose")
            if raw is None:
                raw = request.get("q_home")
            if raw is None:
                return {"ok": False, "code": "BadRequest", "error": "set_home 需要 home_pose（7 个弧度值）"}
            if not hasattr(self._sim, "set_home"):
                return {"ok": False, "code": "Unsupported", "error": "当前仿真实例不支持热更新 home_pose"}
            actual_mount = self._sim.mount() if hasattr(self._sim, "mount") else None
            actual_key = self._sim.home_key() if hasattr(self._sim, "home_key") else None
            if actual_key is None and actual_mount in MOUNT_HOME_KEYS:
                actual_key = MOUNT_HOME_KEYS[actual_mount]
            req_mount = request.get("mount")
            if req_mount is not None:
                req_mount = str(req_mount).strip()
                if req_mount not in MOUNT_HOME_KEYS:
                    return {
                        "ok": False,
                        "code": "BadRequest",
                        "error": f"未知 mount：{req_mount!r}",
                    }
                if actual_mount is not None and req_mount != actual_mount:
                    return {
                        "ok": False,
                        "code": "MountMismatch",
                        "error": f"请求构型 {req_mount} 与运行中 teleop 构型 {actual_mount} 不一致",
                    }
                if (
                    actual_mount is None
                    and actual_key is not None
                    and MOUNT_HOME_KEYS[req_mount] != actual_key
                ):
                    return {
                        "ok": False,
                        "code": "MountMismatch",
                        "error": f"请求构型 {req_mount} 与运行中 teleop home_key={actual_key} 不一致",
                    }
            req_key = request.get("home_key")
            if req_key is not None:
                req_key = str(req_key).strip()
                if req_key not in ("q_home", "single_q_home"):
                    return {
                        "ok": False,
                        "code": "BadRequest",
                        "error": f"未知 home_key：{req_key!r}",
                    }
                if actual_key is not None and req_key != actual_key:
                    return {
                        "ok": False,
                        "code": "MountMismatch",
                        "error": f"请求 home_key={req_key} 与运行中 teleop {actual_key} 不一致",
                    }
            try:
                updated = self._sim.set_home(raw)
            except HomeOutOfRangeError as exc:
                return {"ok": False, "code": "OutOfRange", "error": str(exc)}
            except (TypeError, ValueError) as exc:
                return {"ok": False, "code": "BadRequest", "error": str(exc)}
            reply = {
                "ok": True,
                "home_key": actual_key if actual_key is not None else "q_home",
                "home_pose": updated,
            }
            if actual_mount is not None:
                reply["mount"] = actual_mount
            return reply
        if action == "set_tcp_offset":
            raw = request.get("tcp_offset")
            if raw is None:
                return {"ok": False, "code": "BadRequest", "error": "set_tcp_offset 需要 tcp_offset（3 个米值）"}
            if not hasattr(self._sim, "set_tcp_offset"):
                return {"ok": False, "code": "Unsupported", "error": "当前仿真实例不支持热更新 tcp_offset"}
            try:
                updated = self._sim.set_tcp_offset(raw)
            except RuntimeError as exc:
                return {"ok": False, "code": "Busy", "error": str(exc)}
            except (TypeError, ValueError) as exc:
                return {"ok": False, "code": "BadRequest", "error": str(exc)}
            return {"ok": True, "tcp_offset": updated}
        return {"ok": False, "code": "UnknownAction", "error": f"未知运行态动作：{action or '(空)'}"}

    def _apply_real_limits(self, side, arm, state):
        lower, upper = state.get("q_min"), state.get("q_max")
        if lower is None and upper is None:
            if side not in self._warned_missing_limits:
                print(f"[真机][{side}] 跟随端未提供关节限位，沿用当前 IK 限位", flush=True)
                self._warned_missing_limits.add(side)
            return True
        try:
            arm.set_hardware_limits(lower, upper)
        except ValueError as error:
            self.hold(side, f"无法应用真机关节限位: {error}")
            return False
        return True

    def handle_frame(self, data):
        now = time.monotonic()
        if not isinstance(data, dict):
            self.input_fault("无效输入帧")
            return
        if "teleopInputFault" in data:
            self.input_fault(str(data["teleopInputFault"]))
            return
        # timestamp 为源毫秒时钟；仅比较相对经过时间，不要求两机时钟同步。
        stamp = data.get("timestamp")
        if stamp is not None:
            try:
                stamp_ms = float(stamp)
                stamp = stamp_ms / 1000.0
                if not np.isfinite(stamp):
                    raise ValueError("timestamp")
            except (ValueError, TypeError):
                self.input_fault("无效时间戳")
                return
            if self._last_timestamp is not None and stamp <= self._last_timestamp:
                if self._last_frame is None or now-self._last_frame <= self._sim._tuning.tracking["input_timeout"]:
                    return  # 乱序/重复输入不能刷新存活时间。
                self.input_fault("源时间戳重启或长时间重复")
                self._timestamp_origin, self._arrival_origin = stamp, now
            if self._timestamp_origin is None:
                self._timestamp_origin, self._arrival_origin = stamp, now
            delay = (now-self._arrival_origin)-(stamp-self._timestamp_origin)
            if delay > self._sim._tuning.tracking["input_timeout"] or delay < -1.5:
                self.input_fault("输入过期或源时钟跳变")
                # 新时钟基线不解除保持；仍需观察到松开再握持。
                self._timestamp_origin, self._arrival_origin = stamp, now
                self._last_timestamp = stamp
                return
            self._last_timestamp = stamp
            self._last_headset_ts_ms = stamp_ms
        else:
            self._last_headset_ts_ms = None
        self._last_frame = now
        # The headset rebases its tracking space and increments this counter in
        # the same frame. Hold before the per-hand loop so the coordinate jump is
        # never fed into update_pose as motion.
        recenter = self._parse_recenter(data.get("recenter"))
        if recenter is not None:
            previous = self._recenter_prev
            self._recenter_prev = recenter
            if previous is not None and recenter != previous:
                self._recenter_received(recenter)
        for hand_key, side in HAND_TO_SIDE.items():
            if side not in self._sim.arms():
                continue
            arm = self._sim.arms()[side]
            c = data.get(hand_key)
            if c is None or (isinstance(c, dict) and not c.get("tracked", True)):
                self._tracking_missing[side] = True
                # Button release is meaningful even when the pose is unavailable.
                if isinstance(c, dict) and c.get("gripActive") is False:
                    if self._engaged[side] or self._starting[side] is not None:
                        self._sim.pause(side)
                        if self._real is not None:
                            self._real.hold(side)
                    self._engaged[side] = False
                    self._starting[side] = None
                    self._grip_prev[side] = False
                continue
            if not isinstance(c, dict):
                self.hold(side, "无效手柄数据")
                continue
            try:
                pos, quat, grip, trigger, a_btn = _parse_controller(c)
                if (not np.all(np.isfinite(pos)) or not np.all(np.isfinite(quat))
                        or np.linalg.norm(quat) < 1e-8 or not np.isfinite(trigger)):
                    raise ValueError("invalid pose")
            except (ValueError, TypeError, KeyError):
                self.hold(side, "无效手柄位姿")
                continue

            a_prev = self._a_prev[side]
            self._a_prev[side] = a_btn
            if a_btn and not a_prev:
                print("[遥操][%s] A 键按下 → 启动平滑回零" % side, flush=True)
                # 未握持时仿真臂只是出厂 home，未必等于真机实测位姿（尤其刚重启，
                # 仿真从 home 起步）。不先同步就等于拿「仿真已在 home」去算回零，
                # 整段直接 no-op —— 真机不动。按实测同步后再插值。
                if self._real is not None:
                    state = self._real.get_state(
                        side, arm._tuning.tracking["feedback_timeout"])
                    if state is None:
                        self.hold(side, "A 回零前缺少新鲜实机关节反馈")
                        continue
                    if not self._apply_real_limits(side, arm, state):
                        continue
                    if not self._engaged[side]:
                        try:
                            arm.sync_measured(state["q"])
                        except ValueError as error:
                            self.hold(side, f"A 回零前实机同步失败: {error}")
                            continue
                try:
                    if hasattr(self._sim, "start_homing"):
                        self._sim.start_homing(side, now)
                    elif hasattr(arm, "start_homing"):
                        arm.start_homing(now)
                except HomeOutOfRangeError as error:
                    self.hold(side, f"A 回零被拒绝（home 超限）: {error}")
                    continue
                # 本桥发起的回零在按下这一刻已确认过新鲜反馈；回零期间的单拍
                # 反馈超时不应把它打断（否则要按两下），仅在一直拿不到反馈时由
                # 主循环的超时保护兜底。
                self._homing_by_bridge[side] = True
                self._engaged[side] = False
                self._blocked[side] = False
                self._starting[side] = None
            self._check_tracking_lost(side, arm, now)
            self._tracking_missing[side] = False
            self._last_seen[side] = now
            self._last_pose[side] = (pos, quat)
            prev = self._grip_prev[side]
            if not grip:
                if prev or self._engaged[side] or self._starting[side] is not None:
                    self._sim.pause(side)
                    self._engaged[side] = False
                    self._starting[side] = None
                    if self._real is not None:
                        self._real.hold(side)
                self._blocked[side] = False
            elif not prev and not self._blocked[side]:
                # 每次握持以新鲜实测构型锚定，绝不自动 movej 到 home。
                state = None
                if self._real is not None:
                    state = self._real.get_state(side, arm._tuning.tracking["feedback_timeout"])
                    if state is None:
                        self.hold(side, "缺少新鲜实机关节反馈")
                    elif not self._apply_real_limits(side, arm, state):
                        state = None
                if self._real is None:
                    try:
                        self._sim.start(side, pos, quat, now)
                        self._engaged[side] = True
                    except ValueError as error:
                        self.hold(side, str(error))
                elif state is not None:
                    self._real.start(side)
                    self._starting[side] = now
            self._grip_prev[side] = grip

            # 仅在跟踪激活时更新绝对位姿（未激活时 update_pose 内部直接返回）
            self._sim.update_pose(side, pos, quat, now)
            if self._engaged[side] and not arm._active:
                self.hold(side, arm._hold_reason or "目标跟踪停止")

    def tick(self, now=None):
        """固定频率控制，与输入帧到达解耦。"""
        now = time.monotonic() if now is None else now
        measured = {}
        for side, arm in self._sim.arms().items():
            self._check_tracking_lost(side, arm, now)
            homing = getattr(arm, "is_homing", lambda: False)()
            if self._real is not None:
                self._real.request_state(side)
                state = self._real.get_state(side, arm._tuning.tracking["feedback_timeout"])
                if state is not None and not self._apply_real_limits(side, arm, state):
                    continue
                if self._starting[side] is not None:
                    if now-self._last_seen[side] > arm._tuning.tracking["input_timeout"]:
                        self.hold(side, "等待启动时手柄输入超时")
                    elif self._real.command_error(side):
                        self.hold(side, "实机启动失败: " + self._real.command_error(side))
                    elif now-self._starting[side] > 5.0:
                        self.hold(side, "等待实机启动确认超时")
                    elif (self._real.is_started(side) and state is not None
                          and not self._tracking_missing[side]):
                        try:
                            arm.sync_measured(state["q"])
                            pos, quat = self._last_pose[side]
                            self._sim.start(side, pos, quat, now)
                            self._engaged[side] = True
                            self._starting[side] = None
                        except ValueError as error:
                            self.hold(side, str(error))
                if self._engaged[side] and self._real.command_error(side):
                    self.hold(side, "实机命令失败: " + self._real.command_error(side))
                # 回零期间不要因为单拍反馈超时就 hold 中止：回零的 q 帧会让服务端
                # 状态回复变慢，一次超时就把刚启动的回零打断，表现为“按两下才回零”。
                # 例外：GUI 等外部直接发起的回零没经过 A 键的新鲜反馈检查，仍需拦截。
                if (self._engaged[side]
                        or (homing and not self._homing_by_bridge[side])) and state is None:
                    self.hold(side, "实机关节反馈超时")
                    continue
                elif state is not None:
                    measured[side] = state
            if homing:
                if self._real is not None and not self._homing_started[side]:
                    # 回零（A/X 或 GUI 键）不受 grip 触发，客户端不会走 start 握手；
                    # 而真机服务端只在 following=True 时执行 q 帧，空闲/刚重启的服务会
                    # 把整段回零帧静默丢弃（仿真动、真机不动）。start 幂等（已在跟随
                    # 时服务端直接返回 already）；发送失败（尚未连上）时下一拍重试。
                    self._homing_started[side] = self._real.start(side)
            else:
                self._homing_started[side] = False
                self._homing_by_bridge[side] = False
            if arm._active and self._tracking_missing[side]:
                arm.suspend_tracking(now)
            elif arm._active or homing:
                # 回零（A/X 键）期间 _active 为 False，但插值仍要按控制周期推进，
                # 否则 start_homing 只打日志、手臂永远不动。
                try:
                    feedback = measured.get(side)
                    arm.tick(now,
                             None if feedback is None else feedback["q"],
                             None if feedback is None else feedback.get("cmd_q"))
                except (ValueError, RuntimeError, np.linalg.LinAlgError) as error:
                    self.hold(side, "控制求解失败: %s" % error)
                if self._engaged[side] and not arm._active:
                    self.hold(side, arm._hold_reason or "目标跟踪停止")
        names, positions = self._sim.get_joint_states()
        if self._ros_pub is not None:
            self._ros_pub.publish(names, positions)
        if self._real is not None:
            self._send_real(positions)
        if self._joint_pub is not None:
            self._publish_joint_telemetry(now, positions)
        # marker 已在各 arm.tick() 内刷新（几何线段限频 5 Hz），此处不再重复绘制：
        # 重复一次等于加倍 GUI 同步 IPC，会把控制环拖慢、饿死真机跟随看门狗。
        if hasattr(self._sim, "poll_keyboard"):
            self._sim.poll_keyboard()

    def _publish_joint_telemetry(self, now, positions):
        """异步发布遥操侧三路关节角（解算 ik、仿真当前 sim_current、仿真下发 sim_command）。"""
        arms = self._sim.arms()
        ordered = [side for side in ("left", "right") if side in arms]
        for index, side in enumerate(ordered):
            arm = arms[side]
            arm_q = positions[index * 7:(index + 1) * 7]
            is_homing = getattr(arm, "is_homing", lambda: False)()
            if hasattr(arm, "joint_telemetry_snapshot"):
                snap = arm.joint_telemetry_snapshot()
                ik_q = snap["ik_q"]
                ik_valid = snap["ik_valid"]
                ik_state = snap["ik_state"]
                ik_meta = {"backend": snap["ik_backend"]}
                sim_cur_q = snap["sim_current_q"]
                sim_cmd_q = snap["sim_command_q"]
                sim_state = snap["sim_state"]
            else:
                active = bool(getattr(arm, "_active", False))
                hold_reason = getattr(arm, "_hold_reason", None)
                sim_state = ("active" if active else
                             "homing" if is_homing else
                             "hold" if (self._blocked[side] or hold_reason) else "idle")
                ik_valid = active and not self._tracking_missing[side]
                ik_q = list(arm_q) if ik_valid else None
                ik_state = "ok" if ik_valid else ("suspended" if active else sim_state)
                ik_meta = None
                sim_cur_q = list(arm_q)
                sim_cmd_q = list(arm_q)

            if self._blocked[side] and sim_state == "idle":
                sim_state = "hold"
                if not ik_valid:
                    ik_state = "hold"

            last_frame = getattr(self, "_last_frame", None)
            if ik_valid and last_frame is not None:
                ik_meta = dict(ik_meta or {})
                ik_meta["input_age_ms"] = round(max(0.0, (now - last_frame) * 1000.0), 2)
                headset_ts = getattr(self, "_last_headset_ts_ms", None)
                if headset_ts is not None:
                    ik_meta["headset_ts_ms"] = headset_ts

            self._joint_pub.publish(
                STREAM_IK, side, ik_q,
                valid=ik_valid, state=ik_state, ts_s=now, meta=ik_meta,
            )
            self._joint_pub.publish(
                STREAM_SIM_CURRENT, side, sim_cur_q,
                valid=True, state=sim_state, ts_s=now,
            )

            if self._real is None:
                cmd_active = bool(getattr(arm, "_active", False)) or is_homing
                cmd_state = ("homing" if is_homing else
                             ("suspended" if self._tracking_missing[side] else "ok")
                             if cmd_active else sim_state)
                self._joint_pub.publish(
                    STREAM_SIM_COMMAND, side,
                    sim_cmd_q if cmd_active else None,
                    valid=cmd_active, state=cmd_state, ts_s=now,
                )
            else:
                streaming = (self._engaged[side] and getattr(arm, "_active", False)) or is_homing
                if not streaming and (now - self._last_idle_cmd_pub[side] >= 0.2):
                    self._last_idle_cmd_pub[side] = now
                    connected = getattr(self._real, "is_connected", lambda _s: True)(side)
                    idle_state = ("disconnected" if not connected else
                                  "hold" if (self._blocked[side] or sim_state == "hold")
                                  else "idle")
                    self._joint_pub.publish(
                        STREAM_SIM_COMMAND, side, None,
                        valid=False, state=idle_state, ts_s=now,
                    )

    def _send_real(self, positions):
        """把仿真关节角拆成左右臂各 7 维，逐帧下发给真机桥接客户端。"""
        arms = self._sim.arms()
        ordered = [side for side in ("left", "right") if side in arms]
        for index, side in enumerate(ordered):
            arm = arms[side]
            is_homing = getattr(arm, "is_homing", lambda: False)()
            if (self._engaged[side] and arm._active) or is_homing:
                q_slice = positions[index*7:(index+1)*7]
                raw_vel = getattr(arm, "_command_velocity", None)
                if raw_vel is not None:
                    try:
                        dq_list = [float(x) for x in raw_vel]
                        self._real.send_q(side, q_slice, dq_list)
                        continue
                    except TypeError:
                        pass
                self._real.send_q(side, q_slice)


async def _control_loop(bridge):
    period = 1.0 / bridge._sim._cfg.freq
    while True:
        bridge.drain_input()
        started = time.monotonic()
        bridge.tick(started)
        await asyncio.sleep(max(0.001, period-(time.monotonic()-started)))


async def main(host, port, dual, side, use_ros, viewer, ik, real, real_left, real_right,
               tcp_offset=None, tuning=None, probe=None, sim_config=None,
               upright=False, controller_kwargs=None,
               source=DEFAULT_SOURCE, arm_id=DEFAULT_ARM_ID,
               zenoh_mode=DEFAULT_ZENOH_MODE,
               zenoh_connect=DEFAULT_ZENOH_CONNECT,
               zenoh_listen=DEFAULT_ZENOH_LISTEN,
               joint_telemetry=True, joint_tcp=None, **_legacy_kwargs):
    # 单进程：直接实例化 pybullet 遥操仿真（viewer 决定显示后端）
    sim = LiteArmTeleopSim(dual=dual, viewer=viewer, side=side, upright=upright,
                           ik_backend=ik,
                           tcp_offset=tcp_offset, tuning=tuning, probe=probe,
                           sim_config=sim_config)

    ros_pub = None
    if use_ros and _HAS_ROS:
        ros_pub = JointStatePublisher()
        print("ROS2 /joint_states 发布已启动")
    elif use_ros:
        print("[警告] rclpy 不可用，跳过 ROS2 发布（用 --no-ros 静默）")

    joint_pub = None
    if joint_telemetry or joint_tcp:
        # source == "zenoh" 时复用 ZenohFrameSource 的同一个会话，避免单进程双会话端口冲突
        joint_pub = AsyncJointPublisher(
            arm_id=arm_id,
            zenoh_enabled=bool(joint_telemetry and source != "zenoh"),
            zenoh_mode=zenoh_mode,
            zenoh_connect=zenoh_connect,
            zenoh_listen=(),
            tcp_listen=joint_tcp,
        ).start()
        notes = []
        if joint_telemetry:
            notes.append("zenoh=%s" % joints_topic(arm_id))
        if joint_pub.tcp_address:
            notes.append("tcp=%s:%d" % joint_pub.tcp_address)
        print("关节角实时发布已启动（%s）" % "，".join(notes))

    real_client = None
    if real:
        from real_arm_client import RealArmClient
        real_client = RealArmClient(left_addr=real_left, right_addr=real_right,
                                    joint_publisher=joint_pub, arm_id=arm_id)
        print("真机桥接已启用（左臂 %s，右臂 %s）" % (real_left, real_right))

    bridge = TeleopBridge(sim, ros_pub=ros_pub, real_client=real_client,
                          joint_pub=joint_pub,
                          **(controller_kwargs or {}))

    effective_side = bool(side) and not bool(upright)
    print("遥操仿真已就绪（显示=%s，%s）"
          % (viewer, "双臂正装" if (dual and upright)
             else ("双臂侧装" if dual
                   else ("单臂侧装（左臂，左手柄）" if effective_side
                         else "单臂正装（右臂，右手柄）"))))

    control_task = asyncio.create_task(_control_loop(bridge))
    try:
        if source == "zenoh":
            await _serve_zenoh(bridge, arm_id, zenoh_mode, zenoh_connect,
                               zenoh_listen,
                               joint_pub=joint_pub if joint_telemetry else None)
        else:
            await _serve_ws(bridge, host, port)
    finally:
        control_task.cancel()
        try:
            await control_task
        except asyncio.CancelledError:
            pass
        bridge.disconnect()
        if ros_pub is not None:
            ros_pub.shutdown()
        if real_client is not None:
            real_client.close()
        if joint_pub is not None:
            joint_pub.close()
        sim.close()


async def _serve_ws(bridge, host, port):
    async with websockets.serve(lambda ws: _handler(ws, bridge), host, port):
        print("数据源: 自建 WS 监听 ws://{}:{}（头显/浏览器直连本机）".format(host, port))
        await asyncio.Future()  # 持续运行


async def _serve_zenoh(bridge, arm_id, mode, connect, listen, joint_pub=None):
    """订阅中间层帧流，在事件循环主线程保序排空并喂给 TeleopBridge。

    zenoh 回调线程只把样本排进 _LatestFrameQueue 并通过 call_soon_threadsafe 置位
    唤醒事件；出队始终在主线程单点执行（事件到达时立即排空，且每个控制拍 tick 前
    再同步排空一次），消除 asyncio.to_thread 线程池跨拍调度抖动与乱序竞争。
    """
    loop = asyncio.get_running_loop()
    ready = asyncio.Event()
    source = ZenohFrameSource(
        frame_topic(arm_id),
        mode=mode,
        connect=connect,
        listen=listen,
        on_frame=lambda: loop.call_soon_threadsafe(ready.set),
    )
    source.start()
    if joint_pub is not None and source._session is not None:
        joint_pub.set_zenoh_session(source._session)
    rpc_queryable = None
    if source._session is not None:
        def _on_rpc_query(query):
            try:
                raw = bytes(query.payload).decode("utf-8") if query.payload is not None else "{}"
                data = json.loads(raw) if raw.strip() else {}
            except (ValueError, TypeError, UnicodeDecodeError):
                data = None

            def _reply(result):
                try:
                    query.reply(
                        query.key_expr,
                        json.dumps(result, ensure_ascii=False).encode("utf-8"),
                    )
                except Exception:
                    pass

            if loop.is_closed():
                _reply({"ok": False, "code": "ShuttingDown", "error": "teleop 正在退出"})
                return

            async def _exec():
                return bridge.handle_runtime_command(data)

            try:
                fut = asyncio.run_coroutine_threadsafe(_exec(), loop)
            except RuntimeError as exc:
                _reply({"ok": False, "code": "ShuttingDown", "error": str(exc)})
                return

            def _done(done_fut):
                try:
                    _reply(done_fut.result())
                except Exception as exc:
                    _reply({"ok": False, "code": type(exc).__name__, "error": str(exc)})

            fut.add_done_callback(_done)

        rpc_queryable = source._session.declare_queryable(
            teleop_rpc_topic(arm_id), _on_rpc_query
        )
    print("数据源: 中间层 zenoh 订阅 %s" % source.describe())
    state = {"n": 0}

    def drain():
        for raw in source.drain():
            _handle_raw(bridge, raw, state)

    bridge.set_input_drain(drain)
    try:
        while True:
            ready.clear()
            drain()
            try:
                await asyncio.wait_for(ready.wait(), timeout=RECV_TIMEOUT_S)
            except asyncio.TimeoutError:
                pass
    finally:
        bridge.set_input_drain(None)
        if rpc_queryable is not None:
            try:
                rpc_queryable.undeclare()
            except Exception:
                pass
        if joint_pub is not None:
            joint_pub.detach_zenoh()
        source.stop()
        print("[zenoh] 收帧 %d，丢帧 %d%s"
              % (source.frames_received, source.frames_dropped,
                 "" if source.last_error is None else "，最近一次: %s" % source.last_error))


def _handle_raw(bridge, raw, state):
    """一条原始 JSON 文本 → 遥操语义。两个数据源共用（首帧打诊断）。"""
    try:
        data = json.loads(raw)
    except (ValueError, TypeError):
        bridge.input_fault("无效 JSON 输入")
        return
    state["n"] += 1
    if state["n"] == 1:
        # 诊断：打印首帧原始数据，确认字段名/结构
        print("[诊断] 首帧原始数据: %s" % raw[:600], flush=True)
    bridge.handle_frame(data)


async def _handler(websocket, bridge):
    print("客户端已连接")
    state = {"n": 0}
    try:
        async for message in websocket:
            _handle_raw(bridge, message, state)
    except websockets.exceptions.ConnectionClosed:
        print("客户端已断开")
    finally:
        bridge.disconnect()


def _build_parser():
    """命令行接口。

    所有 `default=` 都是 `argparse.SUPPRESS`：**没给过**的参数不出现在 namespace
    里，这样它才不会用「命令行的默认值」盖掉配置文件里显式写的值。真正的默认值
    只有一个来源 —— `config/teleop.yaml`（缺键时再退回出厂常量）。
    """
    ap = argparse.ArgumentParser(
        description="LiteArm VR 遥操服务（中间层 zenoh 订阅 / WS 监听 + pybullet 逆解"
                    " + 可选 RViz2）")
    ap.add_argument("--config", default=None, metavar="PATH",
                    help="配置文件（默认 config/teleop.yaml）；命令行显式给的项更优先")
    ap.add_argument("--source", choices=["zenoh", "ws"], default=argparse.SUPPRESS,
                    help="VR 数据源：zenoh=订阅中间层帧流（出厂，话题 "
                         "litearm/v4/{arm}/vr_frame，由 litearm-vr-bridge 转发）/ "
                         "ws=自建 WS 监听，头显直连 --host:--port")
    ap.add_argument("--arm-id", default=argparse.SUPPRESS, metavar="ARM",
                    help="zenoh 话题里的 arm 段（出厂 armA）；必须与桥的 "
                         "ZENOH_ARM_ID、litearm-server --arm-id 一致")
    ap.add_argument("--zenoh-mode", choices=["client", "peer", "router"],
                    default=argparse.SUPPRESS,
                    help="zenoh 会话模式（出厂 peer：连不上只后台重试，桥后起"
                         "也能接上；client 要求开会话时就已连上，桥没起会报错退出）")
    ap.add_argument("--zenoh-connect", default=argparse.SUPPRESS, metavar="EP[,EP…]",
                    help="zenoh 主动连的端点（出厂 tcp/127.0.0.1:7447 = 同机的桥）；"
                         "多个用逗号分隔")
    ap.add_argument("--zenoh-listen", default=argparse.SUPPRESS, metavar="EP[,EP…]",
                    help="zenoh 监听端点（出厂空 = 不监听；同机的桥已经占了 7447）")
    ap.add_argument("--host", default=argparse.SUPPRESS)
    ap.add_argument("--port", type=int, default=argparse.SUPPRESS)
    ap.add_argument("--dual", action=argparse.BooleanOptionalAction,
                    default=argparse.SUPPRESS,
                    help="加载双臂 URDF（默认单臂侧装）；配 --upright 为双臂正装")
    ap.add_argument("--upright", action=argparse.BooleanOptionalAction,
                    default=argparse.SUPPRESS,
                    help="正装模式（单臂=单臂正装/右手柄；与 --dual 同用=双臂正装无立柱）")
    ap.add_argument("--side", action=argparse.BooleanOptionalAction,
                    default=argparse.SUPPRESS,
                    help="单臂侧装 = 单左臂（默认开启；左手柄驱动、home/映射取双臂侧装左臂，"
                         "真机走 :9001；传 --no-side 或 --upright 切单臂正装）")
    ap.add_argument("--q-home", type=float, nargs=7, default=argparse.SUPPRESS,
                    metavar="Q",
                    help="侧装（单/双臂）的 home 七关节角（弧度）；覆盖 sim.q_home")
    ap.add_argument("--single-q-home", type=float, nargs=7,
                    default=argparse.SUPPRESS, metavar="Q",
                    help="正装（单/双臂）的 home 七关节角（弧度）；覆盖 sim.single_q_home")
    ap.add_argument("--viewer", choices=["gui", "rviz", "none"], default=argparse.SUPPRESS,
                    help="显示后端：gui=pybullet 窗口（默认）/ rviz=RViz2 / "
                         "none=无窗口（DIRECT，不起 RViz2）")
    ap.add_argument("--ik", choices=["pin", "pybullet", "exact"],
                    default=argparse.SUPPRESS,
                    help="IK 后端：pybullet=calculateInverseKinematics（出厂）/ "
                         "pin=pinocchio+pink（抗奇异）/ "
                         "exact=精确任务速度（不可行时受限阻尼跟随）")
    ap.add_argument("--deadband-scale", type=float, default=argparse.SUPPRESS,
                    metavar="S",
                    help="静止死区阈值的乘数：1.0=出厂值，0.0=关掉死区"
                         "（出厂值 t_out=0.3mm / r_out=3mrad 空间滞回）")
    ap.add_argument("--smooth-alpha", type=float, default=argparse.SUPPRESS,
                    metavar="A",
                    help="自适应二阶低通在60Hz下的基础响应权重，取值 (0, 1]；1.0=不平滑")
    ap.add_argument("--resume-margin", type=float, default=argparse.SUPPRESS,
                    metavar="M",
                    help="--ik exact 兼容参数（出厂 1.0，连续限幅不使用开关滞回）")
    ap.add_argument("--task-residual-tolerance", type=float,
                    default=argparse.SUPPRESS, metavar="T",
                    help="--ik exact 判定精确求解可行的残差比例上限，出厂 1e-3")
    ap.add_argument("--manip-weight", type=float, default=argparse.SUPPRESS,
                    metavar="W",
                    help="--ik pin 的操纵度任务权重；0=关闭（出厂），调大会牺牲工具精度")
    ap.add_argument("--control-frame", choices=["tool", "base_link"],
                    default=argparse.SUPPRESS,
                    help="旋转增量读在哪个系：tool=末端局部系（出厂，现状）/ "
                         "base_link=基座系（绕世界轴转，与平移同源）")
    ap.add_argument("--base-link-signs", type=float, nargs=3,
                    default=argparse.SUPPRESS, metavar=("X", "Y", "Z"),
                    help="--control-frame base_link 用的逐轴旋转符号（未重测时勿乱改）")
    ap.add_argument("--ros", action=argparse.BooleanOptionalAction,
                    dest="ros", default=argparse.SUPPRESS,
                    help="发布 ROS2 /joint_states（默认开；--no-ros 关掉）")
    ap.add_argument("--tcp-offset", type=float, nargs=3,
                    default=argparse.SUPPRESS, metavar=("X", "Y", "Z"),
                    help="末端偏移量(米，本体系)：操作者控制的工具点相对 tip link 的"
                         "偏移；传 0 0 0 = 控制法兰")
    ap.add_argument("--probe", default=argparse.SUPPRESS, metavar="JSONL",
                    help="数据探针：把每帧各阶段的量写成 JSONL（诊断跳变用，"
                         "见 scripts/probe.py）")
    ap.add_argument("--joint-telemetry", action=argparse.BooleanOptionalAction,
                    default=argparse.SUPPRESS,
                    help="实时异步发布三路关节角 ik/sim_current/sim_command"
                         "（默认开，走 zenoh vr_joints）")
    ap.add_argument("--joint-tcp", default=argparse.SUPPRESS, metavar="HOST:PORT",
                    help="额外开启关节角本地 TCP JSON 行流广播地址（无 zenoh 时亦可订阅）")
    ap.add_argument("--real", action=argparse.BooleanOptionalAction,
                    default=argparse.SUPPRESS,
                    help="启用真机桥接：把仿真关节角下发到 arm_follow_server")
    ap.add_argument("--real-left", default=argparse.SUPPRESS,
                    help="左臂 arm_follow_server 地址 host:port")
    ap.add_argument("--real-right", default=argparse.SUPPRESS,
                    help="右臂 arm_follow_server 地址 host:port")
    # 末端执行器实际控制已迁至独立节点 scripts/effector_node.py；
    # 这里保留同一组参数仅用于在启动时按设备预设选择 tcp_offset（并保持与冻结版参数兼容）。
    ap.add_argument("--effector", default=argparse.SUPPRESS, metavar="KIND",
                    help="末端设备预设（仅用于启动时选择 tcp_offset）：none | gripper | hand | 自定义 profile")
    ap.add_argument("--no-effector", dest="effector", action="store_const", const="none",
                    default=argparse.SUPPRESS,
                    help="裸臂模式（禁用末端设备预设，使用 tuning.tcp_offset）")
    ap.add_argument("--effector-driver", default=argparse.SUPPRESS, metavar="DRIVER",
                    help="兼容参数：透传给独立 effector_node.py")
    ap.add_argument("--effector-remote", default=argparse.SUPPRESS, metavar="TARGET",
                    help="兼容参数：透传给独立 effector_node.py")
    ap.add_argument("--spawn-effector", action=argparse.BooleanOptionalAction,
                    default=argparse.SUPPRESS,
                    help="兼容参数（本服务不直接拉起 effector_node.py）")
    ap.add_argument("--hand", action=argparse.BooleanOptionalAction,
                    default=argparse.SUPPRESS,
                    help="末端预设=灵巧手（自动选择 effector.hand_tcp_offset；控制由独立 effector_node.py 执行）")
    ap.add_argument("--hand-remote", default=argparse.SUPPRESS,
                    help="灵巧手服务 hand_server.py 地址 host:port（供独立节点与启动校验用）")
    ap.add_argument("--gripper", action=argparse.BooleanOptionalAction,
                    default=argparse.SUPPRESS,
                    help="末端预设=夹爪（自动选择 effector.gripper_tcp_offset；控制由独立 effector_node.py 执行）")
    ap.add_argument("--gripper-remote", default=argparse.SUPPRESS,
                    help="夹爪服务 gripper_server.py 地址 host:port（供独立节点与启动校验用）")
    ap.add_argument("--trigger-threshold", type=float, default=argparse.SUPPRESS,
                    help="兼容配置项（由独立 effector_node.py 读取）")
    ap.add_argument("--debounce-s", type=float, default=argparse.SUPPRESS,
                    help="兼容配置项（由独立 effector_node.py 读取）")
    ap.add_argument("--min-close-s", type=float, default=argparse.SUPPRESS,
                    help="兼容配置项（由独立 effector_node.py 读取）")
    ap.add_argument("--double-click-s", type=float, default=argparse.SUPPRESS,
                    help="旧配置兼容项，固定锚点模式不再用双击grip回home")
    return ap


# CLI 选项 → 配置文件路径。命令行**显式给过**的项按这张表覆盖配置文件。
_OPTION_PATHS = {
    "source": "vr.source",
    "arm_id": "vr.arm_id",
    "zenoh_mode": "vr.zenoh_mode",
    "zenoh_connect": "vr.zenoh_connect",
    "zenoh_listen": "vr.zenoh_listen",
    "host": "server.host",
    "port": "server.port",
    "dual": "robot.dual",
    "upright": "robot.upright",
    "side": "robot.side",
    "q_home": "sim.q_home",
    "single_q_home": "sim.single_q_home",
    "viewer": "robot.viewer",
    "probe": "robot.probe",
    "joint_telemetry": "telemetry.enabled",
    "joint_tcp": "telemetry.tcp_listen",
    "ik": "tuning.ik",
    "tcp_offset": "tuning.tcp_offset",
    "deadband_scale": "tuning.deadband_scale",
    "smooth_alpha": "tuning.smooth_alpha",
    "resume_margin": "tuning.resume_margin",
    "task_residual_tolerance": "tuning.task_residual_tolerance",
    "manip_weight": "tuning.manip_weight",
    "control_frame": "tuning.control_frame",
    "base_link_signs": "tuning.base_link_signs",
    "ros": "server.publish_ros",
    "real": "real.enabled",
    "real_left": "real.left_addr",
    "real_right": "real.right_addr",
    "effector": "effector.kind",
    "effector_driver": "effector.driver",
    "effector_remote": "effector.remote",
    "hand": "effector.hand",
    "hand_remote": "effector.hand_remote",
    "gripper": "effector.gripper",
    "gripper_remote": "effector.gripper_remote",
    "trigger_threshold": "controller.trigger_threshold",
    "debounce_s": "controller.debounce_s",
    "min_close_s": "controller.min_close_s",
    "double_click_s": "controller.double_click_s",
}


def _merge_args(cfg_data, args):
    """配置文件打底，命令行**显式给过**的项覆盖它。"""
    for dest, path in _OPTION_PATHS.items():
        if hasattr(args, dest):
            set_path(cfg_data, path, getattr(args, dest))
    if not bool(get(cfg_data, "robot.dual", False)):
        if getattr(args, "upright", None) is True and not hasattr(args, "side"):
            set_path(cfg_data, "robot.side", False)
        elif getattr(args, "side", None) is True and not hasattr(args, "upright"):
            set_path(cfg_data, "robot.upright", False)
    return cfg_data


if __name__ == "__main__":
    parser = _build_parser()
    args = parser.parse_args()
    print("[配置] %s" % (args.config or DEFAULT_PATH))
    base_cfg = load(args.config)

    try:
        selection = resolve_effector_selection(
            base_cfg,
            cli_effector=getattr(args, "effector", None),
            cli_gripper=getattr(args, "gripper", None),
            cli_hand=getattr(args, "hand", None),
            cli_driver=getattr(args, "effector_driver", None),
            cli_remote=getattr(args, "effector_remote", None),
            cli_gripper_remote=getattr(args, "gripper_remote", None),
            cli_hand_remote=getattr(args, "hand_remote", None),
            cli_tcp_offset=getattr(args, "tcp_offset", None),
            default_tcp_offset=tuple(DEFAULT_TCP_OFFSET),
        )
    except EffectorConfigError as err:
        parser.error(str(err))

    cfg = _merge_args(base_cfg, args)

    def C(path, default):
        return get(cfg, path, default)

    if selection.fallback_warning:
        print(selection.fallback_warning, flush=True)
    print(
        "[末端配置] 末端设备=%s 服务=%s tcp_offset=%s m（来源=%s）"
        % (selection.kind, selection.remote or "-", list(selection.tcp_offset),
           selection.offset_source),
        flush=True,
    )

    probe = None
    probe_path = C("robot.probe", None)
    if probe_path:
        from probe import JsonlWriter
        probe = JsonlWriter(probe_path)
        print("数据探针已启用 → %s（诊断用，正常遥操请勿开）" % probe_path)

    _dual = bool(C("robot.dual", False))
    _upright = bool(C("robot.upright", False))
    _side = bool(C("robot.side", True)) and not _upright
    asyncio.run(main(
        C("server.host", "0.0.0.0"), int(C("server.port", 8765)),
        _dual, _side,
        use_ros=bool(C("server.publish_ros", True)),
        viewer=C("robot.viewer", "gui"), ik=C("tuning.ik", "pybullet"),
        upright=_upright,
        source=C("vr.source", DEFAULT_SOURCE),
        arm_id=C("vr.arm_id", DEFAULT_ARM_ID),
        zenoh_mode=C("vr.zenoh_mode", DEFAULT_ZENOH_MODE),
        zenoh_connect=C("vr.zenoh_connect", DEFAULT_ZENOH_CONNECT),
        zenoh_listen=C("vr.zenoh_listen", DEFAULT_ZENOH_LISTEN),
        real=bool(C("real.enabled", False)),
        real_left=C("real.left_addr", "127.0.0.1:9001"),
        real_right=C("real.right_addr", "127.0.0.1:9002"),
        tcp_offset=list(selection.tcp_offset),
        probe=probe,
        joint_telemetry=bool(C("telemetry.enabled", True)),
        joint_tcp=C("telemetry.tcp_listen", None),
        tuning=tuning_from_config(cfg),
        sim_config=sim_config_from_config(cfg)))
