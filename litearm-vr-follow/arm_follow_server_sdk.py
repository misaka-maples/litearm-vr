#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
LiteArm 七轴真机遥操跟随服务 (pylitearm SDK 版)。

链路:
  VR(ws_echo_server.py) --TCP/JSON--> 本服务 --CAN socketcan(can0)--> DM 电机
                                                                    (经 STM32 gs_usb 桥)

对外协议与 arm_follow_server.py 完全一致 (VR 端无需改动):
  {"cmd":"home"}            回零 (Arm.home, 阻塞)
  {"cmd":"movej","q":[7]}   关节轨迹到位 (Arm.movej, 阻塞)
  {"cmd":"q","q":[7]}       一帧 7 关节角目标, 逐帧跟随 (Arm.joint_follow)
  {"cmd":"latch"}           就地持位 (停跟随, joint_follow 退出时自动 latch_hold)
  {"cmd":"start"}           开始跟随: connect + 起 joint_follow 后台线程
  {"cmd":"stop"}            急停 (Arm.request_stop → 控制环退出并高刚度持位)
  {"cmd":"ping"}            探活, 返回当前 state/q/fault

⚠️ 与 arm_follow_server_stm32.py (串口 0xA5) 是两条不同的控制路径:
  - 本服务走 can0 (socketcan): STM32 只当 CAN 桥, 控制律在主机 Python (JointFollowController)
  - 串口版走 /dev/ttyACM0: 控制律在 STM32 固件
  - 二者互斥, 不能同时占同一批电机; 跑本服务前先确保 can0 已 up
    (sudo ip link set can0 up type can bitrate 1000000)

⚠️ 真机会真实运动! 运行前确认机械臂上电、工作区无人、急停在手边。

用法:
  python3 arm_follow_server_sdk.py --iface can0 --host 0.0.0.0 --tcp-port 9001 \
      [--kp 7个] [--kd 7个] [--speed-limit 7个] [--accel-limit 7个] [--sp 0.5]
"""
import argparse
import json
import inspect
import os
import socket
import sys
import threading
import time

from measured_state import sdk_response

from pylitearm import Arm, ArmState, default_config_path


def _to7(v):
    try:
        vals = [float(x) for x in v]
    except (TypeError, ValueError):
        return None
    return vals if len(vals) == 7 else None


class ArmFollowServer:
    """接收 VR JSON, 串行驱动 pylitearm.Arm 真机。"""

    def __init__(self, config=None, iface="can0", dry_run=False,
                 kp=None, kd=None, speed_limit=None, accel_limit=None,
                 sp=0.5, engage_sec=0.3, joint_publisher=None,
                 arm_name=None, arm_id=None, default_arm="left"):
        self._config = config or default_config_path()
        print(f"[真机] pylitearm.Arm config={self._config} iface={iface} "
              f"dry_run={dry_run}", flush=True)
        self._arm = Arm(self._config, iface=iface, dry_run=dry_run)
        # Same resolved motor configuration used by the SDK's joint-limit wall.
        config_info = getattr(self._arm, "config_info", {})
        motors = config_info.get("data", {}).get("motors", {})
        limits = [motors.get(f"joint{i}", {}).get("limits", {}) for i in range(1, 8)]
        self._joint_limits = {}
        if all("q_min" in limit and "q_max" in limit for limit in limits):
            self._joint_limits = {key: [float(limit[key]) for limit in limits]
                                  for key in ("q_min", "q_max")}
        self._iface = iface          # CAN 接口；随 ping 回包上报，供状态端标名
        self._kp = _to7(kp) if kp else None
        self._kd = _to7(kd) if kd else None
        self._speed_limit = _to7(speed_limit) if speed_limit else None
        self._accel_limit = _to7(accel_limit) if accel_limit else None
        self._sp = sp
        self._engage_sec = engage_sec

        self._lock = threading.RLock()
        self._q_target = None      # 最近一帧 VR 目标 [7], None=持位
        self._following = False
        self._holding = False
        self._target_received_at = 0.0
        self._follow_thread = None
        self._feedback_only = False
        self._shutdown = threading.Event()
        self._joint_pub = joint_publisher
        self._explicit_arm = bool(arm_name)
        self._explicit_arm_id = bool(arm_id)
        self._arm_name = str(arm_name or default_arm or "left")
        self._arm_id = str(arm_id or "armA")
        self._last_upstream_seq = None
        self._telemetry_thread = None
        if self._joint_pub is not None:
            self._start_telemetry_thread()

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
                             name="sdk-joint-telemetry")
        self._telemetry_thread = t
        t.start()

    def _telemetry_loop(self) -> None:
        """按 SDK 电机反馈原生更新事件发布 real_measured；过期/断连/故障绝不复用旧值。"""
        import time as _t
        stale_s = 0.25
        heartbeat_s = 0.20
        last_counts = None
        last_fresh_s = None
        last_bad_state = None
        last_bad_emit_s = -1e9
        shutdown = getattr(self, "_shutdown", None)

        while shutdown is None or not shutdown.is_set():
            pub = getattr(self, "_joint_pub", None)
            if pub is None:
                return
            if shutdown is not None and shutdown.wait(0.005):
                return
            now_s = _t.monotonic()
            with self._lock:
                arm_name = getattr(self, "_arm_name", "left")
                arm_id = getattr(self, "_arm_id", "armA")

            disconnected_val = getattr(globals().get("ArmState", None),
                                       "DISCONNECTED", "disconnected")
            try:
                arm_state = getattr(self._arm, "state", None)
                if arm_state == disconnected_val:
                    if last_bad_state != "disconnected" or (now_s - last_bad_emit_s >= heartbeat_s):
                        pub.publish(
                            "real_measured", arm_name, None,
                            valid=False, state="disconnected", arm_id=arm_id,
                            ts_s=now_s, ts_kind="host_recv",
                        )
                        last_bad_state = "disconnected"
                        last_bad_emit_s = now_s
                    continue
                st = self._arm.get_state()
            except Exception as exc:  # noqa: BLE001
                if last_bad_state != "disconnected" or (now_s - last_bad_emit_s >= heartbeat_s):
                    pub.publish(
                        "real_measured", arm_name, None,
                        valid=False, state="disconnected", arm_id=arm_id,
                        ts_s=now_s, ts_kind="host_recv",
                        meta={"error": str(exc)},
                    )
                    last_bad_state = "disconnected"
                    last_bad_emit_s = now_s
                continue

            joints = (st.get("feedback") or {}).get("joints") or []
            fault = st.get("fault")
            if fault:
                if last_bad_state != "fault" or (now_s - last_bad_emit_s >= heartbeat_s):
                    pub.publish(
                        "real_measured", arm_name, None,
                        valid=False, state="fault", arm_id=arm_id,
                        ts_s=now_s, ts_kind="host_recv",
                    )
                    last_bad_state = "fault"
                    last_bad_emit_s = now_s
                continue

            all_fresh = (
                len(joints) == 7
                and all(j.get("fresh") is True for j in joints)
            )
            if not all_fresh:
                if last_bad_state != "stale" or (now_s - last_bad_emit_s >= heartbeat_s):
                    pub.publish(
                        "real_measured", arm_name, None,
                        valid=False, state="stale", arm_id=arm_id,
                        ts_s=now_s, ts_kind="host_recv",
                    )
                    last_bad_state = "stale"
                    last_bad_emit_s = now_s
                continue

            has_received = all("received" in j for j in joints)
            counts = tuple(int(j.get("received", 0)) for j in joints) if has_received else None
            if counts is not None and counts == last_counts:
                if last_fresh_s is not None and (now_s - last_fresh_s > stale_s):
                    if last_bad_state != "stale" or (now_s - last_bad_emit_s >= heartbeat_s):
                        pub.publish(
                            "real_measured", arm_name, None,
                            valid=False, state="stale", arm_id=arm_id,
                            ts_s=now_s, ts_kind="host_recv",
                        )
                        last_bad_state = "stale"
                        last_bad_emit_s = now_s
                continue

            last_counts = counts
            ages = [float(j.get("age_s") or 0.0) for j in joints]
            max_age = max(ages) if ages else 0.0
            if max_age > stale_s:
                if last_bad_state != "stale" or (now_s - last_bad_emit_s >= heartbeat_s):
                    pub.publish(
                        "real_measured", arm_name, None,
                        valid=False, state="stale", arm_id=arm_id,
                        ts_s=now_s, ts_kind="host_recv",
                    )
                    last_bad_state = "stale"
                    last_bad_emit_s = now_s
                continue

            min_age = max(0.0, min(ages)) if ages else 0.0
            sample_ts_s = now_s - min_age
            last_fresh_s = sample_ts_s
            last_bad_state = None
            hw_seq = sum(counts) if counts is not None else None
            pub.publish(
                "real_measured", arm_name, st.get("q"),
                valid=True, state="ok", arm_id=arm_id,
                hw_seq=hw_seq, ts_s=sample_ts_s, ts_kind="host_recv",
            )

    # ---- joint_follow 目标提供者 (每控制周期由 SDK 回调) ----
    def _target_provider(self):
        import time as _t
        with self._lock:
            if not self._holding and _t.monotonic() - self._target_received_at > 0.25:
                self._q_target = None  # lost sender cannot leave a distant target running
            if self._q_target is None:
                return None          # joint_follow 用当前 q_cmd 持位
            q_out = list(self._q_target)
            up_seq = getattr(self, "_last_upstream_seq", None)
        self._emit_follow_cmd(q_out, valid=True, state="ok", upstream_seq=up_seq)
        return (q_out, None)

    def _follow_loop(self):
        try:
            self._arm.joint_follow(
                self._target_provider,
                K=self._kp, B=self._kd,
                speed_limit=self._speed_limit, accel_limit=self._accel_limit,
                engage_sec=self._engage_sec)
        except Exception as e:
            print(f"[真机] 跟随退出: {e!r}", flush=True)
        finally:
            with self._lock:
                self._following = False

    def _join_follow(self, timeout=3.0):
        t = self._follow_thread
        if t is not None and t.is_alive() and t is not threading.current_thread():
            t.join(timeout)

    def _ensure_connected(self):
        if self._feedback_only:
            self._arm.close()  # read-only close never parks/enables the arm
            self._feedback_only = False
        st = self._arm.state
        if st in (ArmState.DISCONNECTED, ArmState.FAULT):
            self._arm.connect()
        elif st == ArmState.DISABLED:
            self._arm.enable()

    # ---- 命令处理 ----
    def handle(self, msg: dict) -> dict:
        self._absorb_identity(msg)
        cmd = msg.get("cmd")

        if cmd == "start":
            if not callable(getattr(self._arm, "joint_follow", None)):
                return {"ok": False, "cmd": cmd, "error": "SDK does not provide joint_follow"}
            self._holding = False
            if self._following:
                return {"ok": True, "cmd": cmd}
            self._ensure_connected()
            self._arm.request_stop()      # 清掉可能的进行中运动
            self._join_follow()
            with self._lock:
                self._q_target = None
                self._following = True
            t = threading.Thread(target=self._follow_loop, daemon=True,
                                 name="joint_follow")
            self._follow_thread = t
            t.start()
            return {"ok": True, "cmd": cmd}

        if cmd == "q":
            q7 = _to7(msg.get("q")) if isinstance(msg.get("q"), (list, tuple)) else None
            if q7 is None:
                return {"ok": False, "error": "q 必须是 7 个数值"}
            raw_up_seq = msg.get("seq")
            up_seq = int(raw_up_seq) if isinstance(raw_up_seq, int) and not isinstance(raw_up_seq, bool) else None
            with self._lock:
                self._holding = False
                self._target_received_at = time.monotonic()
                self._q_target = q7
                self._last_upstream_seq = up_seq
            return {"ok": True, "cmd": cmd}

        if cmd == "movej":
            q7 = _to7(msg.get("q")) if isinstance(msg.get("q"), (list, tuple)) else None
            if q7 is None:
                return {"ok": False, "error": "q 必须是 7 个数值"}
            self._ensure_connected()
            self._arm.request_stop()
            self._join_follow()
            with self._lock:
                self._following = False
            print(f"[真机] movej → {[round(x, 4) for x in q7]} (阻塞中)", flush=True)
            ok = self._arm.movej(q7, speed=self._sp)
            print(f"[真机] movej 到位 ok={ok}", flush=True)
            return {"ok": ok, "cmd": cmd}

        if cmd == "home":
            self._ensure_connected()
            self._arm.request_stop()
            self._join_follow()
            with self._lock:
                self._following = False
            print("[真机] home 回零 (阻塞中)", flush=True)
            ok = self._arm.home(speed=0.3)
            print(f"[真机] home 到位 ok={ok}", flush=True)
            return {"ok": ok, "cmd": cmd}

        if cmd == "hold":
            measured = sdk_response(self._arm, msg.get("request_id"))
            with self._lock:
                # None means the SDK provider holds its actual current command,
                # not the previous remote target. Do not stop/restart the loop.
                if not getattr(self, "_holding", False):
                    self._q_target = list(measured["q"]) if measured["valid"] else None
                self._holding = True
            self._emit_follow_cmd(None, valid=False, state="hold")
            return {"ok": True, "cmd": cmd, "measured": measured["valid"]}

        if cmd == "latch":
            self._arm.request_stop()      # joint_follow 退出时自动 latch_hold 当前
            self._join_follow()
            with self._lock:
                self._following = False
            return {"ok": True, "cmd": cmd}

        if cmd == "stop":
            self._arm.request_stop()
            with self._lock:
                self._following = False
            return {"ok": True, "cmd": cmd}

        if cmd == "state":
            # Obtain feedback before grip/start without enabling or moving motors.
            if self._arm.state == ArmState.DISCONNECTED:
                if "read_only" not in inspect.signature(self._arm.connect).parameters:
                    return {"ok": True, "cmd": "state", "request_id": msg.get("request_id"),
                            "valid": False, "q": None, "age_s": None,
                            "error": "SDK needs connect(read_only=True) for pre-grip feedback"}
                self._arm.connect(read_only=True)
                self._feedback_only = True
            return self._stamp_server_clock(
                {**sdk_response(self._arm, msg.get("request_id")),
                 **{key: list(values) for key, values in self._joint_limits.items()}}
            )

        if cmd == "ping":
            try:
                st = self._arm.get_state()
                return {"ok": True, "state": st["state"], "q": st["q"],
                        "fault": st["fault"], "port": self._iface}
            except Exception as e:
                return {"ok": True, "state": self._arm.state.value, "port": self._iface,
                        "connected": False, "error": str(e)}

        return {"ok": False, "error": f"unknown cmd {cmd!r}"}

    # ---- TCP 服务 (JSON 每行一条, 同 arm_follow_server.py) ----
    def serve(self, host, port):
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as srv:
            srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            srv.bind((host, port))
            srv.listen(5)
            print(f"[服务] 监听 {host}:{port}", flush=True)
            while True:
                conn, addr = srv.accept()
                print(f"[服务] 客户端接入: {addr}", flush=True)
                threading.Thread(target=self._serve_conn, args=(conn, addr),
                                 daemon=True).start()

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
                        try:
                            resp = self.handle(msg)
                        except Exception as e:
                            resp = {"ok": False, "error": repr(e)}
                    try:
                        conn.sendall((json.dumps(resp) + "\n").encode())
                    except OSError:
                        return
        print(f"[服务] 客户端断开: {addr}", flush=True)


def main():
    p = argparse.ArgumentParser(description="LiteArm 七轴真机遥操跟随服务 (pylitearm SDK)")
    p.add_argument("--config", default=None, help="litearm.yaml 路径 (缺省用随包默认)")
    p.add_argument("--iface", default="can0", help="CAN 接口 (STM32 gs_usb 桥 = can0)")
    p.add_argument("--dry-run", action="store_true", help="无硬件仿真 (不连 CAN)")
    p.add_argument("--host", default="0.0.0.0")
    p.add_argument("--tcp-port", type=int, default=9001)
    p.add_argument("--kp", type=float, nargs=7, default=None, help="跟随刚度 K 7 个 (Nm/rad)")
    p.add_argument("--kd", type=float, nargs=7, default=None, help="跟随阻尼 B 7 个")
    p.add_argument("--speed-limit", type=float, nargs=7, default=None, help="速度限幅 7 个 (rad/s)")
    p.add_argument("--accel-limit", type=float, nargs=7, default=None, help="加速度限幅 7 个 (rad/s^2)")
    p.add_argument("--sp", type=float, default=0.5, help="movej 速度倍率 0~1")
    p.add_argument("--engage-sec", type=float, default=0.3, help="跟随接管软缓冲秒数")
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
    server = ArmFollowServer(args.config, args.iface, args.dry_run,
                             args.kp, args.kd, args.speed_limit, args.accel_limit,
                             args.sp, args.engage_sec, joint_publisher=joint_pub,
                             arm_name=args.arm, arm_id=args.arm_id,
                             default_arm=default_arm)
    try:
        server.serve(args.host, args.tcp_port)
    finally:
        server._shutdown.set()
        if joint_pub is not None:
            joint_pub.close()


if __name__ == "__main__":
    main()
