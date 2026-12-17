#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
LiteArm 七轴真机遥操跟随服务 (STM32 直连版)。

链路:
  VR(ws_echo_server.py) --TCP/JSON--> 本服务 --串口 0xA5--> STM32(litearm-stm32) --CAN--> 机械臂

串口这一层用 **litearm SDK**（`github/litearm/litearm-python`，包名 `litearm`，唯一依赖
pyserial）。SDK 自带读线程与状态解码，故本服务不再自带 `arm_console.py` 那套收发/解码。

对外协议与 arm_follow_server.py 完全一致 (VR 端无需改动):
  {"cmd":"home"}        回零位 (CMD_HOME, 阻塞到到位)
  {"cmd":"movej","q":[7]} 关节轨迹到位 (CMD_MOVE_J, 阻塞到到位)
  {"cmd":"q","q":[7]}   一帧 7 关节角目标, 逐帧跟随 (默认 JOINT_FOLLOW 0x08; 可选 MOVE_JS / MOVE_J / MOVE_MIT_ALL)
  {"cmd":"latch"}       置位: 就地持位 (movej 到当前角, 固件到位增刚持位)
  {"cmd":"start"}       开始跟随: 使能 + 读当前角 + following=True
  {"cmd":"stop"}        急停 (EMERGENCY_STOP)
  {"cmd":"ping"}        探活, 返回当前 q/状态

⚠️ 真机会真实运动! 运行前确认机械臂上电、工作区无人、急停在手边。

用法:
  python3 arm_follow_server_stm32.py --port /dev/ttyACM0 --host 0.0.0.0 --tcp-port 9001 \
      [--mode jf|js|j|mit] [--kp 7个] [--kd 7个] [--sp 0.5]
"""
import argparse
import json
import math
import signal
import socket
import struct
import sys
import threading
import time

from measured_state import SequenceFreshness, response as measured_response

from litearm import Arm as LitearmArm
from litearm import _protocol as _P
from litearm.errors import LiteArmError


# ---- STM32 状态帧解码: 已删除 ----
# 旧版这里自己按 flags(2B)+seq(2B)+每关节 21B 解状态帧。改用 litearm SDK 后，
# SDK 自带读线程把固件 100Hz 被动流解成 `RobotState`（mode/mode_name/flag_names/
# joints 都在），本文件不再需要自己的解码器。


def _to7(v):
    try:
        vals = [float(x) for x in v]
    except (TypeError, ValueError):
        return None
    return vals if len(vals) == 7 else None


class Stm32Arm:
    """STM32 串口封装 —— 底层是 litearm SDK (`github/litearm/litearm-python`)。

    SDK 自己起读线程消费固件 100Hz 的被动状态流（`get_state()` 返回最近一帧的缓存，
    不额外取帧），所以本类**不再自己读串口、不再自己解状态帧、不再自己做串口写互斥**
    —— 那三件事 SDK 都做了（含写锁与逐帧应答队列）。

    与旧 `arm_console` 版的对应关系:
      `LiteArm(port)` + `.ser` + `.recv_frame` + `.send`  →  SDK 的传输层与命令方法
      `decode_status()`                                  →  `RobotState`
      `CMD_*` / `RSP_*` / `MODE_NAMES` / `FLAG_NAMES`    →  `litearm._protocol`
    本类只把 `RobotState` 适配成本服务内部沿用的 dict 形状（flags/mode/mode_name）。
    """

    def __init__(self, port=None, transport_factory=None):
        self._feedback_freshness = SequenceFreshness()
        self._feedback_lock = threading.Lock()
        # port=None ⇒ 交给 SDK 用 find_cdc_port() 自动发现 (VID:PID 1d50:606f)。
        # transport_factory 是给离线测试注桩用的（litearm.testing.FakeTransport）。
        self._arm = LitearmArm(port, transport_factory=transport_factory).connect()
        deadline = time.time() + 3.0
        while time.time() < deadline and self._raw_state() is None:
            time.sleep(0.02)
        if self._raw_state() is None:
            raise RuntimeError("3s 内未收到 STM32 状态帧, 检查串口/固件是否运行")

    def _raw_state(self):
        """litearm 的 `RobotState`（读缓存帧，不发新请求）；无帧时 None。"""
        return self._arm.get_state().value

    # ---- 查询 ----
    def get_q(self):
        """当前 7 关节角；尚无状态帧时 None（调用方须判空）。"""
        st = self._raw_state()
        return list(st.q) if st is not None else None

    def get_joint_limits(self):
        """读回固件中当前生效的软限位。"""
        params = self._arm.params.all_joint_params()
        return [p.q_min for p in params], [p.q_max for p in params]

    def read_feedback_frame(self):
        """零串口 I/O 读取 SDK 读线程最新一帧与主机接收单调时间戳。

        返回 `(hw_seq, frame_mono_s, q_list, n_joints, joint_fault, link_error)`。
        """
        ack = getattr(self._arm, "_ack", None)
        reader_err = getattr(ack, "_reader_error", None) if ack is not None else None
        if reader_err is not None:
            return (None, None, None, 0, 0, str(reader_err))
        try:
            raw_msg = self._arm.get_state()
        except Exception as exc:  # noqa: BLE001
            return (None, None, None, 0, 0, str(exc))
        st = getattr(raw_msg, "value", raw_msg)
        if st is None:
            return (None, None, None, 0, 0, "no_state")
        ts_s = float(getattr(raw_msg, "timestamp", 0.0) or 0.0)
        return (int(st.seq), ts_s, list(st.q), int(st.n), int(st.joint_fault), None)

    def get_state(self):
        """本服务内部沿用的 dict 形状；无帧时 None。"""
        st = self._raw_state()
        if st is None:
            return None
        return {"seq": st.seq, "mode": st.mode, "mode_name": st.mode_name,
                "flags": list(st.flag_names), "n": st.n,
                # `enabled` = flags bit9（固件 1.5.0 起上报），**唯一可靠**的"已使能"
                # 判据：`flag_names` 只看 bit0..5，这一位不在其中。
                # `joint_fault` = G7 断轴位图，非 0 时固件拒绝使能（ERR 0x10/0x06）。
                "enabled": st.enabled, "joint_fault": st.joint_fault,
                "joints": [(j.q, j.dq, j.tau, j.t_mos, j.t_coil, j.err)
                           for j in st.joints]}

    def measured_state(self, request_id):
        with self._feedback_lock:
            st = self._raw_state()
            if st is None:
                return measured_response(request_id, error="no measured state")
            age = self._feedback_freshness.age(st.seq)
            valid = age is not None and st.n == 7 and st.joint_fault == 0
            return measured_response(request_id, st.q, age, valid,
                                     None if valid else "feedback stream not yet verified")


    @property
    def n(self):
        st = self._raw_state()
        return st.n if st is not None else 0

    # ---- 命令 ----
    def enable(self, attempts=12):
        """清故障后使能, 返回**是否真的已使能**。

        判据: 状态帧 `enabled` 位 (flags bit9) 为真 且 `joint_fault == 0`。
        ⚠ **不能用 mode 判**: 固件 `ctrl_enable`→`do_enable_motors` 只置 `g_arm.enabled`,
        **不改 mode**（mode 由首个运动命令才切到 MOVE_J/MIT_ALL）—— 使能成功后 mode 仍是
        INIT(0), 拿 "mode not in (0,6)" 判「已使能」恒为假 ⇒ enable 明明成功却报失败,
        `_following` 永不置位, 真机收到 `q` 帧也被丢, 表现为"手柄按下臂使能了(变刚)但不动"。

        固件拒绝码 0x03=反馈未齐可重试、0x06=joint_fault/EMERGENCY 锁存须先 reset
        —— SDK 的 `enable(attempts)` 内部已按可重试码重试, 失败会抛错。
        CLEAR_FAULTS 已清 joint_fault; 仍失败则 RESET(清 joint_fault + safety 静态态)
        后重试一次。

        ⚠ SDK 明确记录 `enable()` **在状态帧反映之前就返回**(实测 2.0~3.1 ms 返回,
        而 `enabled` 首次为真要 17.6~48.5 ms) ⇒ 返回后必须**轮询确认**, 不能直接读。
        """
        def _try():
            try:
                self._arm.enable(attempts=attempts)
            except LiteArmError as e:
                print(f"[真机] enable 被拒: {e}", flush=True)
                return False
            end = time.time() + 3.0
            while time.time() < end:
                st = self.get_state()
                if st and st["enabled"] and st["joint_fault"] == 0:
                    return True
                time.sleep(0.05)
            return False

        try:
            self._arm.clear_faults()
        except LiteArmError as e:
            print(f"[真机] clear_faults 被拒: {e}", flush=True)
        if _try():
            return True
        try:
            self._arm.reset()
        except LiteArmError as e:
            print(f"[真机] reset 被拒: {e}", flush=True)
            return False
        return _try()

    def home(self, timeout=30.0):
        """回零: 固件 CMD_HOME(各轴回 URDF 零位舒展姿), 阻塞到到位。

        SDK 的 `home()` 只收 `timeout`(关字), 固件侧速度写死 0.10(低安全速度),
        不接受速度参数。该命令要求先使能, 故未使能时先补一次使能。
        """
        st = self._raw_state()
        if st is None or not st.enabled:
            if not self.enable():
                print("[真机] home 前使能失败", flush=True)
                return False
        try:
            self._arm.home(timeout=timeout)
            return True
        except LiteArmError as e:
            print(f"[真机] home 失败: {e}", flush=True)
            return False

    def movej(self, q7, sp=0.5, timeout=30.0):
        """关节轨迹到位: MOVE_J(绝对角+速度倍率), 阻塞到到位。

        到位判定交给 SDK 的 `_arrive`: 连续数拍**位置不变**(且明确不读上报的 dq ——
        实测臂静止时 dq 仍在 0.007~0.256 rad/s 摆动, 读 dq 会永远判不到位)。

        500ms 保活重发同一目标**保留**(旧 arm_console 版就有): 固件把同目标重发当
        「续期」、不重启 S 曲线; SDK 文档说 MOVE_J 不受 0.1s 命令看门狗约束, 两者
        不冲突, 成本为零而收益是防长距离 MOVE_J 中途被看门狗掐成 fail-soft。
        """
        payload = _P.pack_f32s(q7) + struct.pack("<f", sp)
        stop = threading.Event()

        def _keepalive():
            while not stop.wait(0.5):
                try:
                    self._arm._write_cmd(_P.CMD_MOVE_J, payload)
                except Exception:
                    return

        threading.Thread(target=_keepalive, daemon=True).start()
        try:
            self._arm.movej(q7, speed=sp)
            return True
        except LiteArmError as e:
            print(f"[真机] movej 失败: {e}", flush=True)
            return False
        finally:
            stop.set()

    def send_mit_all(self, q7, kp7, kd7):
        """MIT 透传: 每关节 (q, dq=0, kp, kd, tau=0)。"""
        self._arm.send_mit_all(q7, [0.0] * len(q7), kp7, kd7, [0.0] * len(q7))

    def move_j_stream(self, q7, sp=0.5):
        """轨迹解算流: 每帧发 CMD_MOVE_J (固件 S 曲线 + 前馈, 目标连续则平滑)。

        ⚠ 这里碰了私有的 `_write_cmd` —— **SDK 没有公开的「非阻塞单发 MOVE_J」**:
        `movej()` 会阻塞到位, 其余的要么是笛卡尔、要么语义不同(`move_js` 是 0x03,
        帧里带 dq)。用工作线程跑 `movej()` 也能通, 但那会变成「到了才收下一个目标」,
        与这条模式「每帧重规划」的语义不同, 故宁可碰一次私有方法。
        另外三种模式(`jf`/`js`/`mit`)全部走公开 API。
        """
        self._arm._write_cmd(_P.CMD_MOVE_J, _P.pack_f32s(q7) + struct.pack("<f", sp))

    def move_js_stream(self, q7, dq7):
        """关节伺服流: 每帧发 MOVE_JS (q+dq, 不带 tau_ff)。
        固件 move_js 有内置 G+惯量+摩擦+积分前馈, 且自动钳位到关节限位。

        ⚠ 需调用方按 ≥10Hz 重发, 否则 0.1s 命令看门狗 fail-soft。"""
        self._arm.move_js(q7, dq7)

    def joint_follow_stream(self, q7, dq7, kp7, kd7):
        """从臂跟随流: 每帧发 CMD_JOINT_FOLLOW (固件 1.9.0+)。

        载荷 = q[N] + dq[N] + K[N] + B[N] 各 f32 = 16N 字节, **帧内无 tau** ——
        前馈由固件自算 τ_ff = clamp(G(q_meas) + wall, ±tau_max), 且每帧 watchdog_kick。
        固件复用 ARM_MODE_MOVE_MIT_ALL 并豁免「位置越界/超速」锁存。
        ⚠ 本命令需**周期重发**（fail-soft 看门狗 0.1 s）。"""
        self._arm.joint_follow(q7, dq7, kp7, kd7)

    def emergency(self):
        """急停（SDK 走 guarded=False: 零重力期也永远可达）。"""
        self._arm.emergency_stop()


class ArmFollowServer:
    """接收 VR JSON, 串行驱动 STM32 真机。"""

    # 静止保持（粘滞设定点）：目标逐轴几乎不变则冻结到锚点，滤掉上位机残余的
    # 目标随机游走漂移；一旦变化超 BREAK_EPS 立即破冰。源头(仿真)已加静止死区时
    # 本层≈no-op，作为小阈值安全网。
    REST_EPS = 1e-4    # rad: 逐轴偏差低于此视为"没动"
    BREAK_EPS = 1e-3   # rad: 逐轴偏差达此立即破冰（继续跟随）
    HOLD_FRAMES = 5    # 连续 N 帧"没动"才进入冻结

    # 出厂关节跟随增益（jf / mit 共用，符合达妙 MIT 帧 kp∈[0,500]、kd∈[0,5] 量程）：
    # 按七轴三级电机与负载惯量分级（J1–J2: 97 Nm 肩部大轴，J3–J4: 27 Nm 大臂/肘轴，
    # J5–J7: 12.5 Nm 腕部小轴）。全轴统一 50/2 时前四轴在高速急停后严重欠阻尼并残留
    # 重力/静摩擦死区，而腕部三轴在 50/2 下已过阻尼，故仅提高前四轴刚度与阻尼。
    DEFAULT_KP = (160.0, 180.0, 100.0, 90.0, 50.0, 50.0, 50.0)
    DEFAULT_KD = (4.0, 4.5, 3.5, 3.0, 2.0, 2.0, 2.0)
    MIT_KP_MAX = 500.0
    MIT_KD_MAX = 5.0

    def __init__(self, port, mode="mit", kp=None, kd=None, sp=0.5,
                 q_min=None, q_max=None, max_speed=None, max_accel=None,
                 transport_factory=None, joint_publisher=None,
                 arm_name=None, arm_id=None, default_arm="left"):
        print(f"[真机] 连接 STM32 {port or '(自动发现 CDC)'} mode={mode}", flush=True)
        self._arm = Stm32Arm(port, transport_factory=transport_factory)
        if self._arm.n != 7:
            print(f"[真机] ⚠ 固件关节数={self._arm.n}, 期望 7 (7 关节整臂版)", flush=True)
        self._mode = mode
        self._port = port            # 串口（None=自动发现）；随 ping 回包上报，供状态端标名
        self._sp = sp
        if kp is not None:
            parsed_kp = _to7(kp)
            if parsed_kp is None or not all(math.isfinite(v) and v >= 0.0 for v in parsed_kp):
                raise ValueError("kp 须为 7 个非负有限数")
            self._kp = parsed_kp
        else:
            self._kp = list(self.DEFAULT_KP)
        if kd is not None:
            parsed_kd = _to7(kd)
            if parsed_kd is None or not all(math.isfinite(v) and v >= 0.0 for v in parsed_kd):
                raise ValueError("kd 须为 7 个非负有限数")
            self._kd = parsed_kd
        else:
            self._kd = list(self.DEFAULT_KD)
        if (any(v > self.MIT_KP_MAX for v in self._kp)
                or any(v > self.MIT_KD_MAX for v in self._kd)):
            print(f"[真机] ⚠ kp/kd 超出达妙 MIT 帧常规量程 "
                  f"(kp<={self.MIT_KP_MAX:g}, kd<={self.MIT_KD_MAX:g})", flush=True)
        print(f"[真机] kp={self._kp} kd={self._kd} sp={sp}", flush=True)

        # 关节限位: 默认用 litearm-stm32 固件限位 (与 smooth_wander.py 一致)
        self._q_min = _to7(q_min) if q_min else \
            [-2.949607, -1.797689, -2.80998, -3.07178, -2.80998, -1.553343, -1.553343]
        self._q_max = _to7(q_max) if q_max else \
            [2.949607, 1.797689, 2.80998, 0.593412, 2.80998, 1.553343, 1.553343]
        self._apply_firmware_limits()
        self._max_speed = _to7(max_speed) if max_speed else [2.0] * 7
        self._max_accel = _to7(max_accel) if max_accel else [3.0] * 7
        print(f"[真机] 限位 q_min={self._q_min}", flush=True)
        print(f"[真机] 限位 q_max={self._q_max}", flush=True)

        self._following = False
        self._holding = False
        self._lock = threading.RLock()
        self._q_cmd = None
        self._dq_cmd = [0.0] * 7
        self._last_t = None
        self._last_clamp_warn = 0.0
        self._last_stream_err = 0.0          # 流式帧被 SDK 拒的限频打印时刻
        self._shutdown = threading.Event()   # 优雅关闭标志 (信号触发)
        self._last_target = None             # 最近一帧仿真下发目标(原始, 未 slew)
        self._anchor = None                  # 静止保持锚点(粘滞设定点)
        self._hold_count = 0                 # 连续"目标几乎不变"帧计数
        self._joint_pub = joint_publisher
        self._explicit_arm = bool(arm_name)
        self._explicit_arm_id = bool(arm_id)
        self._arm_name = str(arm_name or default_arm or "left")
        self._arm_id = str(arm_id or "armA")
        self._last_upstream_seq = None
        self._telemetry_thread = None
        if self._joint_pub is not None:
            self._start_telemetry_thread()

    def _apply_firmware_limits(self):
        if (self._q_min is None or self._q_max is None or
                not all(math.isfinite(lo) and math.isfinite(hi) and lo <= hi
                        for lo, hi in zip(self._q_min, self._q_max))):
            raise ValueError("跟随端关节限位须为有效的七轴区间")
        try:
            firmware_min, firmware_max = self._arm.get_joint_limits()
        except (AttributeError, LiteArmError) as error:
            print(f"[真机] 读取固件限位失败，使用跟随配置限位: {error}", flush=True)
            return
        if len(firmware_min) != 7 or len(firmware_max) != 7:
            return  # 非七轴固件不会产生有效实测反馈
        if not all(math.isfinite(lo) and math.isfinite(hi) and lo <= hi
                   for lo, hi in zip(firmware_min, firmware_max)):
            raise ValueError("固件返回无效关节限位")
        lower = [max(lo, fw_lo) for lo, fw_lo in zip(self._q_min, firmware_min)]
        upper = [min(hi, fw_hi) for hi, fw_hi in zip(self._q_max, firmware_max)]
        if any(lo > hi for lo, hi in zip(lower, upper)):
            raise ValueError("跟随配置限位与固件限位没有交集")
        self._q_min, self._q_max = lower, upper

    # ---- slew/限位 ----
    def _clamp_to_joint_limits(self, q):
        out, clamped = [], []
        for i in range(7):
            lo, hi = self._q_min[i], self._q_max[i]
            v = max(lo, min(hi, q[i]))
            if abs(v - q[i]) > 1e-6:
                clamped.append((i, q[i], v))
            out.append(v)
        return out, clamped

    def _reset_slew(self, q):
        self._q_cmd = list(q)
        self._dq_cmd = [0.0] * 7
        self._last_t = None
        self._anchor = list(q)
        self._hold_count = 0

    def _sticky_hold(self, raw):
        """静止保持：目标几乎不变则冻结到锚点(去随机游走漂移)，变化大则破冰跟随。"""
        if self._anchor is None:
            self._anchor = list(raw)
            self._hold_count = 0
            return list(raw)
        dev = max(abs(raw[i] - self._anchor[i]) for i in range(7))
        if dev >= self.BREAK_EPS:            # 实质变化 → 立即破冰并重锚
            self._anchor = list(raw)
            self._hold_count = 0
            return list(raw)
        if dev < self.REST_EPS:              # 几乎不动 → 累计到阈值后冻结
            self._hold_count += 1
            if self._hold_count >= self.HOLD_FRAMES:
                # 只冻结输入目标。限速后的指令可能还在追赶，由 _slew_target 到位后清零速度。
                return list(self._anchor)
        else:
            self._hold_count = 0             # 边缘带内：照常跟随（避免双死区）
        return list(raw)

    def _slew_target(self, raw_target, dt):
        safe_dt = max(dt, 1e-4)
        for i in range(7):
            v_limit = max(1e-4, self._max_speed[i])
            a_limit = max(1e-4, self._max_accel[i])
            dv_max = a_limit * safe_dt
            diff = raw_target[i] - self._q_cmd[i]
            v = self._dq_cmd[i]
            # 连续参考点不能当作逐帧停靠点。求满足下式的最大跟踪速度：
            # |v| * dt + v² / (2a) <= |diff|，为下一帧之后的制动留出行程。
            # 有理化正根，避免小位移时两个相近的数相减。
            distance = abs(diff)
            root = math.sqrt(dv_max ** 2 + 2.0 * a_limit * distance)
            speed = 2.0 * a_limit * distance / (root + dv_max)
            desired_v = math.copysign(min(v_limit, speed), diff)
            # 目标反向时仍按加速度约束减速。位置和速度前馈取自同一步积分。
            v = max(v - dv_max, min(v + dv_max, desired_v))
            self._q_cmd[i] += v * safe_dt
            self._dq_cmd[i] = v
        return list(self._q_cmd)

    def _absorb_identity(self, msg: dict) -> None:
        if not isinstance(msg, dict):
            return
        # 只读轮询（state / ping）可能来自空闲臂侧线程或状态汇总器，不能覆盖活动控制臂标识。
        if msg.get("cmd") in ("state", "ping"):
            return
        arm = msg.get("arm")
        arm_id = msg.get("arm_id")
        with self._lock:
            if not getattr(self, "_explicit_arm", False) and arm in ("left", "right"):
                self._arm_name = arm
            if (not getattr(self, "_explicit_arm_id", False)
                    and isinstance(arm_id, str) and arm_id.strip()):
                self._arm_id = arm_id.strip()

    def _emit_follow_cmd(self, q, *, valid: bool, state: str,
                         upstream_seq=None, meta=None) -> None:
        pub = getattr(self, "_joint_pub", None)
        if pub is None:
            return
        with self._lock:
            arm_name = getattr(self, "_arm_name", "left")
            arm_id = getattr(self, "_arm_id", "armA")
        pub.publish(
            "follow_command", arm_name, q if valid else None,
            valid=valid, state=state, arm_id=arm_id,
            upstream_seq=upstream_seq, meta=meta,
        )

    def _stamp_server_clock(self, reply: dict) -> dict:
        try:
            import time as _t
            from joint_stream import BOOT_ID as _BOOT_ID
            reply["server_mono_ns"] = _t.monotonic_ns()
            reply["server_boot_id"] = _BOOT_ID
        except Exception:  # noqa: BLE001
            pass
        return reply

    def _start_telemetry_thread(self) -> None:
        if getattr(self, "_joint_pub", None) is None:
            return
        t = getattr(self, "_telemetry_thread", None)
        if t is not None and t.is_alive():
            return
        t = threading.Thread(target=self._telemetry_loop, daemon=True,
                             name="stm32-joint-telemetry")
        self._telemetry_thread = t
        t.start()

    def _telemetry_loop(self) -> None:
        """按 STM32 固件状态帧原生到达频率（~100Hz）发布 real_measured。

        仅当固件 `seq` 推进时作为有效新样本发出；超时无新 `seq`、断连或断轴故障时
        发 `valid=False, q=None`，绝不重复发布冻结的缓存角。
        """
        import time as _t
        stale_s = 0.25
        heartbeat_s = 0.20
        last_hw_seq = None
        prev_valid_hw_seq = None
        last_fresh_s = None
        last_bad_state = None
        last_bad_emit_s = -1e9
        ack = getattr(getattr(self._arm, "_arm", None), "_ack", None)
        cond = getattr(ack, "_cond", None)
        last_ack_seq = getattr(ack, "status_seq", -1) if ack is not None else -1

        while not self._shutdown.is_set():
            pub = getattr(self, "_joint_pub", None)
            if pub is None:
                return
            if cond is not None:
                with cond:
                    if (getattr(ack, "status_seq", -1) == last_ack_seq
                            and getattr(ack, "_reader_error", None) is None):
                        cond.wait(0.02)
                    last_ack_seq = getattr(ack, "status_seq", -1)
            else:
                if self._shutdown.wait(0.005):
                    return

            if self._shutdown.is_set():
                return

            now_s = _t.monotonic()
            with self._lock:
                arm_name = getattr(self, "_arm_name", "left")
                arm_id = getattr(self, "_arm_id", "armA")

            hw_seq, frame_ts_s, q, n_j, joint_fault, link_err = (
                self._arm.read_feedback_frame()
            )
            if link_err is not None:
                if last_bad_state != "disconnected" or (now_s - last_bad_emit_s >= heartbeat_s):
                    pub.publish(
                        "real_measured", arm_name, None,
                        valid=False, state="disconnected", arm_id=arm_id,
                        ts_s=now_s, ts_kind="host_recv",
                        meta={"error": link_err},
                    )
                    last_bad_state = "disconnected"
                    last_bad_emit_s = now_s
                continue

            # 首次读无时间戳缓存时需先观察到一次 seq 推进，防止把陈旧帧当成新鲜样本
            if last_hw_seq is None and frame_ts_s <= 0.0:
                last_hw_seq = hw_seq
                continue

            if hw_seq != last_hw_seq:
                last_hw_seq = hw_seq
                sample_ts_s = frame_ts_s if frame_ts_s > 0.0 else now_s
                age_s = max(0.0, now_s - sample_ts_s)
                if age_s <= stale_s:
                    if joint_fault != 0 or n_j != 7:
                        pub.publish(
                            "real_measured", arm_name, None,
                            valid=False, state="fault", arm_id=arm_id,
                            hw_seq=hw_seq, ts_s=sample_ts_s, ts_kind="host_recv",
                            meta={"joint_fault": joint_fault, "n": n_j},
                        )
                        last_bad_state = "fault"
                        last_bad_emit_s = now_s
                    else:
                        hw_gap = (
                            0 if prev_valid_hw_seq is None
                            else ((hw_seq - prev_valid_hw_seq - 1) & 0xFFFF)
                        )
                        prev_valid_hw_seq = hw_seq
                        last_fresh_s = sample_ts_s
                        last_bad_state = None
                        pub.publish(
                            "real_measured", arm_name, q,
                            valid=True, state="ok", arm_id=arm_id,
                            hw_seq=hw_seq, ts_s=sample_ts_s, ts_kind="host_recv",
                            meta={"hw_gap": hw_gap} if hw_gap > 0 else None,
                        )
                    continue

            ref_s = last_fresh_s if last_fresh_s is not None else (
                frame_ts_s if frame_ts_s > 0.0 else (now_s - stale_s - 1.0)
            )
            if now_s - ref_s > stale_s:
                if last_bad_state != "stale" or (now_s - last_bad_emit_s >= heartbeat_s):
                    pub.publish(
                        "real_measured", arm_name, None,
                        valid=False, state="stale", arm_id=arm_id,
                        hw_seq=hw_seq, ts_s=now_s, ts_kind="host_recv",
                    )
                    last_bad_state = "stale"
                    last_bad_emit_s = now_s

    # ---- 命令处理 ----
    def handle(self, msg: dict) -> dict:
        self._absorb_identity(msg)
        cmd = msg.get("cmd")

        if cmd == "start":
            self._holding = False
            # 已在「使能 + 跟随」中则幂等返回，不重跑 enable。
            # 原因：enable → do_enable_motors 会把 cmd.kp/kd 重播为参数表值
            # (mit_kp/kd, 如 J1=400/5)，而 joint_follow 帧的 kp/kd 是 50/2 —— 每按一次
            # start 都会把刚度顶到 400 好几拍，制造一次小刚度脉冲（与 latch 的模式阶跃
            # 同源）。方案 A 下按/松不再切模式，正常跟随期间 start 即幂等；仅在未使能/
            # 有故障时才真正执行使能，保留故障自愈。
            # ⚠ 判「已使能」看 `enabled` 位而非 mode —— 固件使能不切 mode（见 enable()）。
            st = self._arm.get_state()
            with self._lock:
                following = self._following
            if (following and st is not None
                    and st["enabled"] and st["joint_fault"] == 0):
                return {"ok": True, "cmd": cmd, "already": True}
            ok = self._arm.enable()              # 清故障+使能, 返回是否真的已使能
            q = self._arm.get_q()
            if not ok:
                st = self._arm.get_state()
                print(f"[真机] start 使能失败: state={st}", flush=True)
                return {"ok": False, "cmd": cmd,
                        "error": f"使能失败 (flags={st['flags'] if st else '?'}), "
                                 "先 home 回零清关节故障"}
            with self._lock:
                self._following = True
                if q:
                    self._reset_slew(q)
            resp = {"ok": True, "cmd": cmd}
            if q:
                resp["q"] = q
            return resp

        if cmd == "movej":
            q7 = _to7(msg.get("q")) if isinstance(msg.get("q"), (list, tuple)) else None
            if q7 is None:
                return {"ok": False, "error": "q 必须是 7 个数值"}
            with self._lock:
                self._following = False
            print(f"[真机] movej → {[round(x, 4) for x in q7]} (阻塞中)", flush=True)
            ok = self._arm.movej(q7, sp=self._sp)
            print(f"[真机] movej 到位 ok={ok}", flush=True)
            if ok:
                with self._lock:
                    self._following = True
                    self._reset_slew(q7)
            return {"ok": ok, "cmd": cmd}

        if cmd == "q":
            self._holding = False
            q7 = _to7(msg.get("q")) if isinstance(msg.get("q"), (list, tuple)) else None
            if q7 is None:
                return {"ok": False, "error": "q 必须是 7 个数值"}
            raw_up_seq = msg.get("seq")
            up_seq = int(raw_up_seq) if isinstance(raw_up_seq, int) and not isinstance(raw_up_seq, bool) else None
            sent_q = None
            send_err = None
            was_clamped = False
            with self._lock:
                self._last_target = list(q7)   # 记录仿真下发的原始目标
                self._last_upstream_seq = up_seq
                if self._following:
                    q7, clamped = self._clamp_to_joint_limits(q7)
                    was_clamped = bool(clamped)
                    if clamped:
                        now = time.time()
                        if now - self._last_clamp_warn > 2.0:
                            self._last_clamp_warn = now
                            detail = ", ".join(
                                f"J{i+1}: {orig:+.4f}→{new:+.4f} "
                                f"(限位[{self._q_min[i]:+.4f},{self._q_max[i]:+.4f}])"
                                for i, orig, new in clamped)
                            print("[真机] 目标超出关节限位, 已 clamp: %s" % detail,
                                  flush=True)
                    q7 = self._sticky_hold(q7)   # 静止保持：目标几乎不变则冻结去漂移
                    now = time.monotonic()
                    dt = 0.05 if self._last_t is None else max(1e-4, min(0.05, now - self._last_t))
                    self._last_t = now
                    if self._q_cmd is None:
                        self._reset_slew(q7)
                    else:
                        q7 = self._slew_target(q7, dt)
                    try:
                        if self._mode == "j":
                            self._arm.move_j_stream(q7, sp=self._sp)
                        elif self._mode == "js":
                            self._arm.move_js_stream(q7, self._dq_cmd)
                        elif self._mode == "jf":
                            self._arm.joint_follow_stream(q7, self._dq_cmd,
                                                          self._kp, self._kd)
                        else:
                            self._arm.send_mit_all(q7, self._kp, self._kd)
                        sent_q = list(q7)
                    except LiteArmError as e:
                        # 旧 arm_console 的 _send 是 fire-and-forget、不会抛; SDK 会 ——
                        # 而这条分支跑在连接线程里、本文件对 handle() 没有兜底, 抛出会
                        # 直接掐掉该连接。故在此转成响应, 并限频打印(这条路径 100Hz)。
                        send_err = str(e)
                        now = time.time()
                        if now - self._last_stream_err > 2.0:
                            self._last_stream_err = now
                            print(f"[真机] {self._mode} 帧被拒: {e}", flush=True)
            if send_err is not None:
                self._emit_follow_cmd(
                    None, valid=False, state="send_failed",
                    upstream_seq=up_seq, meta={"error": send_err, "mode": self._mode},
                )
                return {"ok": False, "cmd": cmd,
                        "error": f"{self._mode} 帧被拒: {send_err}"}
            if sent_q is not None:
                self._emit_follow_cmd(
                    sent_q, valid=True, state="ok", upstream_seq=up_seq,
                    meta={"clamped": True} if was_clamped else None,
                )
            return {"ok": True, "cmd": cmd}

        if cmd == "hold":
            measured = self._arm.measured_state(msg.get("request_id"))
            send_err = None
            with self._lock:
                q = (self._q_cmd if getattr(self, "_holding", False) else
                     measured["q"] if measured["valid"] else self._q_cmd)
                self._holding = True
                self._last_target = None
                if q is None:
                    return {"ok": False, "cmd": cmd, "error": "no measured or commanded hold position"}
                self._reset_slew(q)
                # Preserve mode and gains; never use movej/latch for grip release.
                if self._following:
                    try:
                        if self._mode == "j":
                            self._arm.move_j_stream(q, sp=self._sp)
                        elif self._mode == "js":
                            self._arm.move_js_stream(q, self._dq_cmd)
                        elif self._mode == "jf":
                            self._arm.joint_follow_stream(q, self._dq_cmd, self._kp, self._kd)
                        else:
                            self._arm.send_mit_all(q, self._kp, self._kd)
                    except LiteArmError as exc:
                        send_err = str(exc)
            if send_err is not None:
                print(f"[真机] hold ({self._mode}) 帧被拒: {send_err}", flush=True)
                self._emit_follow_cmd(
                    None, valid=False, state="send_failed",
                    meta={"error": send_err, "mode": self._mode},
                )
                return {"ok": False, "cmd": cmd, "error": send_err}
            self._emit_follow_cmd(None, valid=False, state="hold")
            return {"ok": True, "cmd": cmd, "measured": measured["valid"]}

        if cmd == "latch":
            with self._lock:
                self._following = False
            q = self._arm.get_q()
            if not q:
                # get_q() 现在无状态帧时返回 None（旧版返回 [0]*7）。若照旧往下走，
                # 会拿 None 去 movej —— 更糟的是若回退成零向量，就等于**命令真机回零**。
                return {"ok": False, "cmd": cmd, "error": "无状态帧, 拒绝持位"}
            # 就地持位: movej 到当前角 -> 固件 MOVE_J 到位增刚持位 (ht_on 关掉内置
            # 积分/摩擦前馈, τ 平滑过渡到 G(q_hold), kp 增 2×), 且固件自己喂狗。
            # 不能用 move_js 持位 (其内置积分前馈在静止态累积稳态误差 -> 极限环震荡)。
            self._arm.movej(q, sp=self._sp)
            return {"ok": True, "cmd": cmd}

        if cmd == "stop":
            with self._lock:
                self._following = False
            self._arm.emergency()
            return {"ok": True, "cmd": cmd}

        if cmd == "home":
            with self._lock:
                self._following = False
            print("[真机] home 回零 (阻塞中)", flush=True)
            ok = self._arm.home()
            print(f"[真机] home 到位 ok={ok}", flush=True)
            return {"ok": ok, "cmd": cmd}

        if cmd == "state":
            measured = self._arm.measured_state(msg.get("request_id"))
            measured["q_min"] = list(self._q_min)
            measured["q_max"] = list(self._q_max)
            with self._lock:
                # Post-clamp/post-sticky-hold/post-slew target that is actually
                # sent to the firmware.  Teleop must compare measured q with
                # this value, not with its faster upstream target, otherwise
                # intentional downstream wrist limiting looks like a fault.
                measured["cmd_q"] = (list(self._q_cmd)
                                     if self._q_cmd is not None else None)
            return self._stamp_server_clock(measured)

        if cmd == "ping":
            st = self._arm.get_state()
            q = self._arm.get_q()
            with self._lock:
                target = list(self._last_target) if self._last_target is not None else None
                anchor = list(self._anchor) if self._anchor is not None else None
                # cmd_q = 经限位钳制/静止保持/梯形 slew **之后**真正下发的目标。
                # 数据探针靠它把「metavr 送来的 target」与「server 决定发的 cmd_q」
                # 分开 —— 不暴露它就无法判断跳变是不是 slew/钳制造成的。
                cmd_q = list(self._q_cmd) if self._q_cmd is not None else None
                following = self._following
            return {"ok": True, "state": st["mode_name"] if st else None,
                    "flags": st["flags"] if st else None,
                    "enabled": st["enabled"] if st else None,
                    "joint_fault": st["joint_fault"] if st else None, "q": q,
                    # 每关节的 q/dq/tau/t_mos/t_coil/err 并行数组，供状态汇总取温度/故障；
                    # st 里早已算好，这里只是原样透出（老消费方忽略新键即可）。
                    "joints": st["joints"] if st else None,
                    # 串口即臂的身份（left/right 会猜错）；状态端据此给 device 标名。
                    "port": self._port,
                    "target": target, "anchor": anchor, "cmd_q": cmd_q,
                    "following": following, "mode": self._mode}

        return {"ok": False, "error": f"unknown cmd {cmd!r}"}

    # ---- TCP 服务 (JSON 每行一条, 同 arm_follow_server.py) ----
    def serve(self, host, port):
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as srv:
            srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            srv.bind((host, port))
            srv.listen(5)
            srv.settimeout(0.5)   # 周期性唤醒, 检查 shutdown 信号
            print(f"[服务] 监听 {host}:{port}", flush=True)
            while not self._shutdown.is_set():
                try:
                    conn, addr = srv.accept()
                except socket.timeout:
                    continue
                print(f"[服务] 客户端接入: {addr}", flush=True)
                threading.Thread(target=self._serve_conn, args=(conn, addr), daemon=True).start()
        # 退出监听循环后: 打断跟随并就地持位 (防塌臂), 再结束进程
        self._interrupt_and_hold()
        pub = getattr(self, "_joint_pub", None)
        if pub is not None:
            pub.close()
        print("[服务] 已安全退出", flush=True)

    def _serve_conn(self, conn, addr):
        with conn:
            conn.settimeout(None)
            buf = b""
            while True:
                try:
                    data = conn.recv(4096)
                except OSError:
                    break
                if not data:
                    break
                buf += data
                while b"\n" in buf:
                    line, buf = buf.split(b"\n", 1)
                    line = line.strip()
                    if not line:
                        continue
                    try:
                        msg = json.loads(line.decode("utf-8", "replace"))
                    except (ValueError, TypeError):
                        resp = {"ok": False, "error": "bad json"}
                    else:
                        if not isinstance(msg, dict):
                            resp = {"ok": False, "error": "bad json"}
                        else:
                            try:
                                resp = self.handle(msg)
                            except LiteArmError as e:
                                print(f"[真机] {msg.get('cmd')} 失败: {e}", flush=True)
                                resp = {"ok": False, "cmd": msg.get("cmd"), "error": str(e)}
                            except Exception as e:
                                print(f"[服务] 处理 {msg.get('cmd')!r} 异常: {e!r}", flush=True)
                                resp = {"ok": False, "cmd": msg.get("cmd"), "error": repr(e)}
                    try:
                        conn.sendall((json.dumps(resp) + "\n").encode())
                    except OSError:
                        return
        print(f"[服务] 客户端断开: {addr}", flush=True)

    # ---- 优雅关闭 (SIGINT/SIGTERM 触发) ----
    def request_shutdown(self):
        """请求优雅关闭 (由信号处理函数调用, 线程安全)。"""
        self._shutdown.set()

    def _interrupt_and_hold(self):
        """打断: 停止跟随并就地持位 (movej 到当前角, 固件增刚持位防塌臂)。"""
        with self._lock:
            self._following = False
        try:
            q = self._arm.get_q()
            if q:
                self._arm.movej(q, sp=self._sp)
                print("[真机] 已打断, 就地持位", flush=True)
        except Exception as e:
            print(f"[真机] 打断持位失败: {e}", flush=True)


def main():
    p = argparse.ArgumentParser(description="LiteArm 七轴真机遥操跟随服务 (STM32 直连)")
    p.add_argument("--port", default="/dev/ttyACM0", help="STM32 USB CDC 串口")
    p.add_argument("--mode", choices=["jf", "js", "j", "mit"], default="jf",
                   help="跟随策略: jf=JOINT_FOLLOW 0x08 固件内伺服环+前馈(推荐, 需固件>=1.9.0) / js=MOVE_JS 关节伺服 / j=MOVE_J 轨迹解算 / mit=MOVE_MIT_ALL 透传(无重力补偿, 慎用)")
    p.add_argument("--host", default="0.0.0.0")
    p.add_argument("--tcp-port", type=int, default=9001)
    p.add_argument("--kp", type=float, nargs=7, default=None, help="位置增益 K 7 个 (jf/joint_follow 与 mit 共用)")
    p.add_argument("--kd", type=float, nargs=7, default=None, help="阻尼增益 B 7 个 (jf/joint_follow 与 mit 共用)")
    p.add_argument("--sp", type=float, default=0.5, help="move_j 速度倍率 0~1")
    p.add_argument("--q-min", type=float, nargs=7, default=None)
    p.add_argument("--q-max", type=float, nargs=7, default=None)
    p.add_argument("--max-speed", type=float, nargs=7, default=None)
    p.add_argument("--max-accel", type=float, nargs=7, default=None)
    p.add_argument("--arm", choices=["left", "right"], default=None,
                   help="臂侧标识（不传则按遥操握手或端口 9001=left/9002=right 自动推断）")
    p.add_argument("--arm-id", default=None,
                   help="Zenoh 话题里的 arm_id 段（默认 armA，或跟随遥操握手自动更新）")
    p.add_argument("--telemetry-zenoh", default="tcp/127.0.0.1:7447",
                   help="实时关节角 Zenoh connect 端点（逗号分隔；传 none 关闭 Zenoh 发布）")
    p.add_argument("--telemetry-zenoh-mode", choices=["peer", "client"], default="peer",
                   help="实时关节角 Zenoh 会话模式（默认 peer）")
    p.add_argument("--telemetry-tcp", default=None, metavar="HOST:PORT",
                   help="可选本地 TCP JSON 行流广播地址（如 127.0.0.1:9102）")
    p.add_argument("--no-telemetry", action="store_true",
                   help="关闭实时关节角发布（real_measured / follow_command）")
    args = p.parse_args()

    joint_pub = None
    if not args.no_telemetry:
        from joint_stream import AsyncJointPublisher, joints_topic
        zenoh_ep = (args.telemetry_zenoh or "").strip()
        use_zenoh = bool(zenoh_ep and zenoh_ep.lower() != "none")
        if use_zenoh or args.telemetry_tcp:
            eff_arm_id = args.arm_id or "armA"
            joint_pub = AsyncJointPublisher(
                arm_id=eff_arm_id,
                zenoh_enabled=use_zenoh,
                zenoh_mode=args.telemetry_zenoh_mode,
                zenoh_connect=zenoh_ep if use_zenoh else (),
                tcp_listen=args.telemetry_tcp,
            ).start()
            notes = []
            if use_zenoh:
                notes.append(f"zenoh={joints_topic(eff_arm_id)}")
            if joint_pub.tcp_address:
                notes.append(f"tcp={joint_pub.tcp_address[0]}:{joint_pub.tcp_address[1]}")
            print(f"[真机] 关节角实时发布已启动（{'，'.join(notes)}）", flush=True)

    default_arm = "right" if args.tcp_port == 9002 else "left"
    server = ArmFollowServer(args.port, args.mode, args.kp, args.kd, args.sp,
                             args.q_min, args.q_max, args.max_speed, args.max_accel,
                             joint_publisher=joint_pub, arm_name=args.arm,
                             arm_id=args.arm_id, default_arm=default_arm)

    # Ctrl+C / kill 时先打断机械臂就地持位, 再退出进程 (防跟随中突然断连塌臂)
    def _on_signal(signum, frame):
        print(f"[服务] 收到信号 {signum}, 打断并退出...", flush=True)
        server.request_shutdown()

    signal.signal(signal.SIGINT, _on_signal)
    signal.signal(signal.SIGTERM, _on_signal)

    server.serve(args.host, args.tcp_port)


if __name__ == "__main__":
    main()
