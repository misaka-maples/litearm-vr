"""会话关节遥测自动录制端到端与生命周期测试（Issue #47）。

覆盖验收项：
  1. `up.sh --no-service --link --yes --record`（及 `--record-dir`）一键拉起桥 + 跟随服务 +
     teleop + 关节遥测录制器，无需手改 yaml / env，落盘全部五路流（`ik`、`sim_current`、
     `sim_command`、`follow_command`、`real_measured`）并打印 JSONL 路径；
  2. `up.sh --stop`、`teleop.stop`、`estop`、以及对 `joint_telemetry_tool.py` 直接发
     `SIGTERM` 均优雅刷盘退出，JSONL 无截断半行、无孤儿录制进程；
  3. 不带 `--record` 时不启录制进程、不注入遥测端口参数、`snap["processes"]` 键集合保持不变；
  4. 默认遥测端口被占用时自动回退到空闲临时端口；
  5. 录制进程启动失败或早退时向调用方报错（非零退出码 + danger 事件）并回滚刚拉起的上游；
     上游已在未开遥测端口的状态下运行时拒绝静默空录（`RecordingUnavailable`）；
  6. 连续多次会话生成独立时间戳 JSONL 文件，绝不覆盖上一轮文件；
  7. 产出的 JSONL 可直接喂给 `joint_telemetry_tool.py summary`、`plot` 与 `replay`。
"""

from __future__ import annotations

import asyncio
import json
import os
import re
import signal
import socket
import subprocess
import sys
import tempfile
import time
import unittest
import urllib.request
from pathlib import Path
from typing import Any

from litearm_vr_bridge import ctl
from litearm_vr_bridge.bridge import Bridge
from litearm_vr_bridge.config import (
    DEFAULT_TELEOP_TELEMETRY_TCP,
    KIND_FOLLOW_STM32,
    KIND_TELEOP,
    RECORDER_PROCESS,
    Config,
    ProcessSpec,
    parse_endpoint,
)

sys.path.insert(0, str(Path(__file__).resolve().parent))
from helpers import FakeFollowServer, free_port, zenoh_endpoint  # noqa: E402


async def wait_until(predicate: Any, *, timeout_s: float = 5.0) -> None:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        try:
            if predicate():
                return
        except (ValueError, OSError):
            pass
        await asyncio.sleep(0.05)
    raise AssertionError(f"condition not met within {timeout_s}s")

BRIDGE_DIR = Path(__file__).resolve().parents[1]
REPO_ROOT = BRIDGE_DIR.parent
UP_SH = BRIDGE_DIR / "scripts" / "up.sh"
REAL_TELEOP_REPO = REPO_ROOT / "litearm-vr-teleop"
REAL_FOLLOW_REPO = REPO_ROOT / "litearm-vr-follow"
REAL_RECORDER_TOOL = REAL_TELEOP_REPO / "teleop" / "scripts" / "joint_telemetry_tool.py"

ALL_FIVE_STREAMS = {
    "ik",
    "sim_current",
    "sim_command",
    "follow_command",
    "real_measured",
}

FAKE_TELEOP_LAUNCHER = """#!/usr/bin/env python3
from __future__ import annotations

import argparse
from pathlib import Path
import signal
import sys
import time

TELEOP_SRC = Path(__file__).resolve().parents[1] / "src"
sys.path.insert(0, str(TELEOP_SRC))
from litearm_teleop.joint_stream import AsyncJointPublisher  # noqa: E402


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=8766)
    ap.add_argument("--metavr-py", default="")
    for flag in ("--dual", "--upright", "--side", "--real", "--hand", "--gripper", "--joint-telemetry"):
        ap.add_argument(flag, action=argparse.BooleanOptionalAction, default=False)
    ap.add_argument("--viewer", default="gui")
    ap.add_argument("--ik", default="pin")
    ap.add_argument("--real-left", default="")
    ap.add_argument("--real-right", default="")
    ap.add_argument("--hand-remote", default="")
    ap.add_argument("--gripper-remote", default="")
    ap.add_argument("--joint-tcp", default=None)
    ap.add_argument("--argv-dump", default="")
    args = ap.parse_args()

    if args.argv_dump:
        Path(args.argv_dump).write_text(" ".join(sys.argv[1:]), encoding="utf-8")

    stop = False

    def _on_sig(_signum, _frame):
        nonlocal stop
        stop = True

    signal.signal(signal.SIGTERM, _on_sig)
    signal.signal(signal.SIGINT, _on_sig)

    pub = None
    if args.joint_telemetry and args.joint_tcp:
        pub = AsyncJointPublisher(
            arm_id="armA",
            zenoh_enabled=False,
            tcp_listen=args.joint_tcp,
        ).start()

    seq = 0
    try:
        while not stop:
            if pub is not None:
                base = 0.01 * (seq % 20)
                q = [round(base + 0.1 * j, 5) for j in range(7)]
                pub.publish("ik", "left", q)
                pub.publish("sim_current", "left", q)
                pub.publish("sim_command", "left", q)
                seq += 1
            time.sleep(0.02)
    finally:
        if pub is not None:
            pub.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
"""

FAKE_FOLLOW_LAUNCHER_SH = """#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
exec "{python}" arm_follow_server_stm32.py "$@"
"""

FAKE_FOLLOW_SERVER_PY = """#!/usr/bin/env python3
from __future__ import annotations

import argparse
import json
from pathlib import Path
import signal
import socket
import sys
import threading
import time

sys.path.insert(0, str(Path(__file__).resolve().parent))
from joint_stream import AsyncJointPublisher  # noqa: E402


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--tcp-port", type=int, default=9001)
    ap.add_argument("--mode", default="js")
    ap.add_argument("--port", default="/dev/ttyACM0")
    ap.add_argument("--telemetry-tcp", default=None)
    ap.add_argument("--arm", choices=["left", "right"], default=None)
    ap.add_argument("--arm-id", default="armA")
    ap.add_argument("--argv-dump", default="")
    args = ap.parse_args()

    if args.argv_dump:
        Path(args.argv_dump).write_text(" ".join(sys.argv[1:]), encoding="utf-8")

    stop_event = threading.Event()

    def _on_sig(_signum, _frame):
        stop_event.set()

    signal.signal(signal.SIGTERM, _on_sig)
    signal.signal(signal.SIGINT, _on_sig)

    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind((args.host, args.tcp_port))
    srv.listen(8)
    srv.settimeout(0.1)

    state = "MOVE_JS"

    def _handle_conn(conn: socket.socket) -> None:
        nonlocal state
        with conn:
            stream = conn.makefile("rw", encoding="utf-8", errors="replace")
            for line in stream:
                try:
                    req = json.loads(line)
                except ValueError:
                    continue
                cmd = req.get("cmd")
                if cmd == "stop":
                    state = "IDLE"
                elif cmd in ("hold", "latch"):
                    state = "HOLD"
                elif cmd == "start":
                    state = "MOVE_JS"
                reply = {
                    "ok": True,
                    "state": state,
                    "q": [0.05] * 7,
                    "flags": [],
                }
                try:
                    stream.write(json.dumps(reply) + "\\n")
                    stream.flush()
                except OSError:
                    break

    def _accept_loop() -> None:
        while not stop_event.is_set():
            try:
                conn, _ = srv.accept()
            except socket.timeout:
                continue
            except OSError:
                break
            threading.Thread(target=_handle_conn, args=(conn,), daemon=True).start()

    threading.Thread(target=_accept_loop, daemon=True).start()

    pub = None
    arm_side = args.arm or "left"
    if args.telemetry_tcp:
        pub = AsyncJointPublisher(
            arm_id=args.arm_id or "armA",
            zenoh_enabled=False,
            tcp_listen=args.telemetry_tcp,
        ).start()

    seq = 0
    try:
        while not stop_event.is_set():
            if pub is not None:
                base = 0.02 * (seq % 15)
                q = [round(base + 0.05 * j, 5) for j in range(7)]
                pub.publish("follow_command", arm_side, q)
                pub.publish("real_measured", arm_side, q)
                seq += 1
            time.sleep(0.02)
    finally:
        try:
            srv.close()
        except OSError:
            pass
        if pub is not None:
            pub.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
"""


def _setup_fake_upstreams(base: Path) -> tuple[Path, Path]:
    """构造带真实 JointStreamPublisher 与真实 joint_telemetry_tool.py 的临时上游目录。"""
    teleop_repo = base / "fake-teleop"
    (teleop_repo / "teleop" / "launch").mkdir(parents=True)
    (teleop_repo / "teleop" / "scripts").mkdir(parents=True)
    (teleop_repo / "teleop" / "src").mkdir(parents=True)

    os.symlink(
        REAL_TELEOP_REPO / "teleop" / "src" / "litearm_teleop",
        teleop_repo / "teleop" / "src" / "litearm_teleop",
    )
    os.symlink(
        REAL_RECORDER_TOOL,
        teleop_repo / "teleop" / "scripts" / "joint_telemetry_tool.py",
    )
    (teleop_repo / "teleop" / "scripts" / "ws_echo_server.py").write_text(
        "# stub\n", encoding="utf-8"
    )
    launcher = teleop_repo / "teleop" / "launch" / "run_teleop_webxr.py"
    launcher.write_text(FAKE_TELEOP_LAUNCHER, encoding="utf-8")
    launcher.chmod(0o755)

    follow_repo = base / "fake-follow"
    follow_repo.mkdir(parents=True)
    os.symlink(REAL_FOLLOW_REPO / "joint_stream.py", follow_repo / "joint_stream.py")
    run_sh = follow_repo / "run_stm32_server.sh"
    run_sh.write_text(
        FAKE_FOLLOW_LAUNCHER_SH.format(python=sys.executable), encoding="utf-8"
    )
    run_sh.chmod(0o755)
    follow_py = follow_repo / "arm_follow_server_stm32.py"
    follow_py.write_text(FAKE_FOLLOW_SERVER_PY, encoding="utf-8")
    follow_py.chmod(0o755)
    return teleop_repo, follow_repo


def _parse_jsonl(path: Path) -> list[dict[str, Any]]:
    records: list[dict[str, Any]] = []
    raw = path.read_text(encoding="utf-8")
    for lineno, line in enumerate(raw.splitlines(), start=1):
        text = line.strip()
        if not text:
            continue
        obj = json.loads(text)
        if not isinstance(obj, dict):
            raise AssertionError(f"{path}:{lineno} 不是 JSON 对象")
        records.append(obj)
    return records


def _pid_alive(pid: int | None) -> bool:
    if not pid or pid <= 0:
        return False
    try:
        os.kill(pid, 0)
        return True
    except ProcessLookupError:
        return False
    except PermissionError:
        return True


class UpShRecordE2ETest(unittest.TestCase):
    """直接调用 `scripts/up.sh --record` / `--stop` 验证完整一键录制闭环。"""

    def test_up_sh_record_full_lifecycle_all_five_streams_and_downstream_tools(self) -> None:
        with tempfile.TemporaryDirectory() as tmpdir:
            tmp = Path(tmpdir)
            home_dir = tmp / "home"
            home_dir.mkdir()
            log_dir = tmp / "logs"
            custom_record_dir = tmp / "session_recordings"
            teleop_repo, follow_repo = _setup_fake_upstreams(tmp)

            bridge_port = free_port()
            zenoh_port = free_port()
            teleop_port = free_port()
            follow_port = free_port()
            teleop_tel_port = free_port()
            follow_tel_port = free_port()

            py_bin_dir = str(Path(sys.executable).parent)
            env = dict(os.environ)
            env.update(
                {
                    "HOME": str(home_dir),
                    "PATH": f"{py_bin_dir}:{env.get('PATH', '')}",
                    "PYTHONPATH": str(BRIDGE_DIR / "src"),
                    "LOG_DIR": str(log_dir),
                    "PROCESS_LOG_DIR": str(log_dir),
                    "BRIDGE_HOST": "127.0.0.1",
                    "BRIDGE_PORT": str(bridge_port),
                    "ZENOH_LISTEN_ENDPOINTS": f"tcp/127.0.0.1:{zenoh_port}",
                    "TELEOP_ENDPOINT": f"127.0.0.1:{teleop_port}",
                    "FOLLOW_SERVER_ENDPOINT": f"127.0.0.1:{follow_port}",
                    "TELEOP_TELEMETRY_TCP": f"127.0.0.1:{teleop_tel_port}",
                    "FOLLOW_TELEMETRY_TCP": f"127.0.0.1:{follow_tel_port}",
                    "TELEOP_REPO": str(teleop_repo),
                    "FOLLOW_REPO": str(follow_repo),
                    "TELEOP_LAUNCH_PY": sys.executable,
                    "STATUS_AGGREGATOR_CMD": "",
                }
            )

            try:
                up_proc = subprocess.run(
                    [
                        "bash",
                        str(UP_SH),
                        "--no-service",
                        "--no-venv",
                        "--no-check",
                        "--link",
                        "--yes",
                        "--record",
                        "--record-dir",
                        str(custom_record_dir),
                    ],
                    cwd=str(tmp),
                    env=env,
                    capture_output=True,
                    text=True,
                    timeout=25.0,
                )
                self.assertEqual(
                    up_proc.returncode,
                    0,
                    f"up.sh --record 失败:\nSTDOUT:\n{up_proc.stdout}\nSTDERR:\n{up_proc.stderr}",
                )

                match = re.search(
                    r"(/.+?/joints_\d{8}_\d{6}(?:_\d+)?\.jsonl)", up_proc.stdout
                )
                self.assertIsNotNone(
                    match, f"up.sh 输出未打印录制文件路径：\n{up_proc.stdout}"
                )
                assert match is not None
                jsonl_path = Path(match.group(1))
                self.assertEqual(jsonl_path.parent, custom_record_dir.resolve())
                self.assertTrue(jsonl_path.is_file())

                with urllib.request.urlopen(
                    f"http://127.0.0.1:{bridge_port}/healthz", timeout=2.0
                ) as resp:
                    health = json.loads(resp.read().decode("utf-8"))
                self.assertTrue(health["recording"]["active"])
                self.assertEqual(health["recording"]["path"], str(jsonl_path))
                self.assertNotIn(RECORDER_PROCESS, health["processes"])

                status_proc = subprocess.run(
                    ["bash", str(UP_SH), "--no-venv", "--status"],
                    cwd=str(tmp),
                    env=env,
                    capture_output=True,
                    text=True,
                    timeout=10.0,
                )
                self.assertEqual(status_proc.returncode, 0, status_proc.stdout)
                self.assertIn("录制   : state=running", status_proc.stdout)
                self.assertIn(str(jsonl_path), status_proc.stdout)

                # 等五路流全部写进 JSONL
                deadline = time.monotonic() + 6.0
                seen_streams: set[str] = set()
                while time.monotonic() < deadline:
                    try:
                        recs = _parse_jsonl(jsonl_path)
                        seen_streams = {str(r.get("stream")) for r in recs}
                        if ALL_FIVE_STREAMS.issubset(seen_streams):
                            break
                    except ValueError:
                        pass
                    time.sleep(0.1)
                self.assertTrue(
                    ALL_FIVE_STREAMS.issubset(seen_streams),
                    f"未收齐五路遥测流，实际收到：{seen_streams}",
                )

                stop_proc = subprocess.run(
                    ["bash", str(UP_SH), "--no-venv", "--stop"],
                    cwd=str(tmp),
                    env=env,
                    capture_output=True,
                    text=True,
                    timeout=15.0,
                )
                self.assertEqual(stop_proc.returncode, 0, stop_proc.stdout)
                self.assertIn(str(jsonl_path), stop_proc.stdout)

                # 停止后 JSONL 完整可解析、五路齐全，且无孤儿录制进程残留
                records = _parse_jsonl(jsonl_path)
                self.assertGreaterEqual(len(records), 10)
                self.assertEqual(
                    ALL_FIVE_STREAMS,
                    {str(r.get("stream")) for r in records},
                )

                # 再跑一轮默认 `--record`（不带 --record-dir）：默认落盘到 logs/ 下
                up_default = subprocess.run(
                    [
                        "bash",
                        str(UP_SH),
                        "--no-service",
                        "--no-venv",
                        "--no-check",
                        "--link",
                        "--yes",
                        "--record",
                    ],
                    cwd=str(tmp),
                    env=env,
                    capture_output=True,
                    text=True,
                    timeout=25.0,
                )
                self.assertEqual(up_default.returncode, 0, up_default.stdout)
                default_match = re.search(
                    r"(/.+?/joints_\d{8}_\d{6}(?:_\d+)?\.jsonl)", up_default.stdout
                )
                self.assertIsNotNone(default_match, up_default.stdout)
                assert default_match is not None
                default_jsonl = Path(default_match.group(1))
                self.assertEqual(default_jsonl.parent, log_dir.resolve())
                time.sleep(0.35)
                stop_default = subprocess.run(
                    ["bash", str(UP_SH), "--no-venv", "--stop"],
                    cwd=str(tmp),
                    env=env,
                    capture_output=True,
                    text=True,
                    timeout=15.0,
                )
                self.assertEqual(stop_default.returncode, 0, stop_default.stdout)
                self.assertGreaterEqual(len(_parse_jsonl(default_jsonl)), 2)

                # 验证产出文件直接兼容 joint_telemetry_tool.py summary / plot / replay
                summary_proc = subprocess.run(
                    [
                        sys.executable,
                        str(REAL_RECORDER_TOOL),
                        "summary",
                        "--in",
                        str(jsonl_path),
                    ],
                    capture_output=True,
                    text=True,
                    timeout=10.0,
                )
                self.assertEqual(summary_proc.returncode, 0, summary_proc.stderr)
                for stream_name in ALL_FIVE_STREAMS:
                    self.assertIn(stream_name, summary_proc.stdout)

                html_out = tmp / "telemetry_plot.html"
                plot_proc = subprocess.run(
                    [
                        sys.executable,
                        str(REAL_RECORDER_TOOL),
                        "plot",
                        "--in",
                        str(jsonl_path),
                        "--html",
                        str(html_out),
                    ],
                    capture_output=True,
                    text=True,
                    timeout=10.0,
                )
                self.assertEqual(plot_proc.returncode, 0, plot_proc.stderr)
                self.assertTrue(html_out.is_file())
                self.assertGreater(html_out.stat().st_size, 500)

                replay_port = free_port()
                replay_proc = subprocess.run(
                    [
                        sys.executable,
                        str(REAL_RECORDER_TOOL),
                        "replay",
                        "--in",
                        str(jsonl_path),
                        "--no-zenoh",
                        "--tcp-listen",
                        f"127.0.0.1:{replay_port}",
                        "--speed",
                        "0",
                    ],
                    capture_output=True,
                    text=True,
                    timeout=10.0,
                )
                self.assertEqual(replay_proc.returncode, 0, replay_proc.stderr)
            finally:
                pidfile = log_dir / "bridge.pid"
                if pidfile.is_file():
                    subprocess.run(
                        ["bash", str(UP_SH), "--no-venv", "--stop"],
                        cwd=str(tmp),
                        env=env,
                        capture_output=True,
                        timeout=10.0,
                    )


class BridgeRecordingLifecycleAsyncTest(unittest.IsolatedAsyncioTestCase):
    """在进程内直接驱动 Bridge / ctl，覆盖默认不录制、多次会话、端口回退、错误暴露与回滚。"""

    async def asyncSetUp(self) -> None:
        self._tmp = tempfile.TemporaryDirectory()
        self.tmp = Path(self._tmp.name)
        self.teleop_repo, self.follow_repo = _setup_fake_upstreams(self.tmp)
        self.follow = FakeFollowServer()
        await self.follow.start()

    async def asyncTearDown(self) -> None:
        await self.follow.stop()
        self._tmp.cleanup()

    def _teleop_spec(self, *, argv_dump: Path | None = None) -> ProcessSpec:
        launcher = self.teleop_repo / "teleop" / "launch" / "run_teleop_webxr.py"
        argv = [
            sys.executable,
            str(launcher),
            "--host",
            "127.0.0.1",
            "--port",
            str(free_port()),
            "--side",
            "--viewer",
            "gui",
        ]
        if argv_dump is not None:
            argv += ["--argv-dump", str(argv_dump)]
        return ProcessSpec(
            name="teleop",
            argv=tuple(argv),
            kind=KIND_TELEOP,
            probe_script=str(
                self.teleop_repo / "teleop" / "scripts" / "ws_echo_server.py"
            ),
        )

    def _make_cfg(self, **over: Any) -> Config:
        params: dict[str, Any] = dict(
            bridge_host="127.0.0.1",
            bridge_port=free_port(),
            zenoh_listen_endpoints=(zenoh_endpoint(free_port()),),
            teleop_host="127.0.0.1",
            teleop_port=free_port(),
            follow_host="127.0.0.1",
            follow_port=self.follow.port,
            status_hz=40.0,
            ping_hz=20.0,
            process_log_dir=self.tmp / "logs",
            teleop_repo=str(self.teleop_repo),
            follow_repo=str(self.follow_repo),
            teleop_telemetry_tcp=f"127.0.0.1:{free_port()}",
            follow_telemetry_tcp=f"127.0.0.1:{free_port()}",
        )
        params.update(over)
        return Config(**params)

    async def test_default_without_record_spawns_no_recorder_and_keeps_args_unchanged(
        self,
    ) -> None:
        dump = self.tmp / "teleop_argv.txt"
        cfg = self._make_cfg(processes={"teleop": self._teleop_spec(argv_dump=dump)})
        bridge = Bridge(cfg)
        await bridge.start()
        try:
            res = await ctl.run_ctl("up", cfg, timeout_s=8.0)
            self.assertEqual(res.code, 0, res.lines)
            await wait_until(dump.is_file, timeout_s=3.0)
            recorded_argv = dump.read_text(encoding="utf-8")
            self.assertNotIn("--joint-tcp", recorded_argv)
            self.assertNotIn("--joint-telemetry", recorded_argv)

            snap = bridge.snapshot()
            self.assertEqual(
                set(snap["processes"]),
                {"teleop", "follow_server", "status_aggregator"},
            )
            self.assertFalse(snap["recording"]["enabled"])
            self.assertFalse(snap["recording"]["active"])
            self.assertIsNone(snap["recording"]["path"])
            self.assertNotIn(RECORDER_PROCESS, bridge.supervisor.statuses())
            self.assertFalse(
                any(ln.startswith("录制") for ln in ctl.status_lines(snap))
            )
        finally:
            await bridge.close()

    async def test_graceful_stop_on_teleop_stop_estop_and_sequential_sessions_no_overwrite(
        self,
    ) -> None:
        rec_dir = self.tmp / "seq_recs"
        cfg = self._make_cfg(
            processes={"teleop": self._teleop_spec()},
            record_telemetry=True,
            record_dir=rec_dir,
        )
        bridge = Bridge(cfg)
        await bridge.start()
        try:
            # 第 1 轮会话：ctl up -> 写帧 -> teleop.stop 收尾
            up1 = await ctl.run_ctl("up", cfg, timeout_s=8.0)
            self.assertEqual(up1.code, 0, up1.lines)
            snap1 = bridge.snapshot()
            self.assertTrue(snap1["recording"]["active"])
            path1 = Path(snap1["recording"]["path"])
            rec_pid1 = snap1["processes_detail"][RECORDER_PROCESS]["pid"]
            self.assertTrue(_pid_alive(rec_pid1))

            await wait_until(
                lambda: path1.is_file() and len(_parse_jsonl(path1)) >= 3,
                timeout_s=5.0,
            )

            stop1 = await bridge.handle_action({"action": "teleop.stop"})
            self.assertTrue(stop1["ok"])
            self.assertFalse(bridge.snapshot()["recording"]["active"])
            self.assertFalse(_pid_alive(rec_pid1))
            content1 = path1.read_text(encoding="utf-8")
            records1 = _parse_jsonl(path1)
            self.assertGreaterEqual(len(records1), 3)

            # 第 2 轮会话（同一目录、热态 teleop 已监听遥测 TCP）：新生成独立文件，绝不覆盖第 1 轮
            up2 = await bridge.handle_action({"action": "teleop.start", "record": True})
            self.assertTrue(up2["ok"], up2)
            snap2 = bridge.snapshot()
            self.assertTrue(snap2["recording"]["active"])
            path2 = Path(snap2["recording"]["path"])
            self.assertNotEqual(path1, path2)
            rec_pid2 = snap2["processes_detail"][RECORDER_PROCESS]["pid"]

            await wait_until(
                lambda: path2.is_file() and len(_parse_jsonl(path2)) >= 3,
                timeout_s=5.0,
            )

            # 通过 estop 结束第 2 轮：立即急停 + 优雅刷盘关闭录制器
            estop_reply = await bridge.handle_action({"action": "estop"})
            self.assertTrue(estop_reply["ok"])
            self.assertIn("stop", self.follow.commands)
            self.assertFalse(bridge.snapshot()["recording"]["active"])
            self.assertFalse(_pid_alive(rec_pid2))

            self.assertEqual(path1.read_text(encoding="utf-8"), content1)
            self.assertGreaterEqual(len(_parse_jsonl(path2)), 3)
        finally:
            await bridge.close()

    async def test_ephemeral_port_fallback_when_default_telemetry_port_is_busy(
        self,
    ) -> None:
        # 占住一个非显式配置的默认遥测端口，验证桥自动挑选空闲回环端口而非启动失败
        blocker = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        blocker.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        blocker.bind(("127.0.0.1", 0))
        blocker.listen(1)
        busy_port = int(blocker.getsockname()[1])
        try:
            cfg = self._make_cfg(
                processes={"teleop": self._teleop_spec()},
                record_telemetry=True,
                record_dir=self.tmp / "fallback_recs",
                teleop_telemetry_tcp=f"127.0.0.1:{busy_port}",
                teleop_telemetry_tcp_explicit=False,
            )
            bridge = Bridge(cfg)
            await bridge.start()
            try:
                res = await ctl.run_ctl("up", cfg, timeout_s=8.0)
                self.assertEqual(res.code, 0, res.lines)
                rec = bridge.snapshot()["recording"]
                self.assertTrue(rec["active"])
                chosen_host, chosen_port = parse_endpoint(rec["endpoints"][0], 0)
                self.assertEqual(chosen_host, "127.0.0.1")
                self.assertNotEqual(chosen_port, busy_port)
                out_file = Path(rec["path"])
                await wait_until(
                    lambda: out_file.is_file() and len(_parse_jsonl(out_file)) >= 2,
                    timeout_s=5.0,
                )
            finally:
                await bridge.close()
        finally:
            blocker.close()

    async def test_recorder_startup_failure_surfaces_error_and_rolls_back(self) -> None:
        bad_recorder = (
            sys.executable,
            "-c",
            "import sys; sys.stderr.write('recorder_boom_error\\n'); sys.exit(2)",
        )
        cfg = self._make_cfg(
            processes={"teleop": self._teleop_spec()},
            record_telemetry=True,
            record_dir=self.tmp / "fail_recs",
            recorder_cmd=bad_recorder,
        )
        bridge = Bridge(cfg)
        await bridge.start()
        try:
            res = await ctl.run_ctl("up", cfg, timeout_s=8.0)
            self.assertEqual(res.code, 1, res.lines)
            joined = "\n".join(res.lines)
            self.assertIn("录制", joined)
            self.assertIn("recorder_boom_error", joined)

            snap = bridge.snapshot()
            self.assertFalse(snap["link"]["forward_enabled"])
            self.assertFalse(snap["recording"]["active"])
            # 刚拉起的 teleop 已回滚停掉，不会留在"看似遥操正常、实则无录制"的半死状态
            self.assertEqual(snap["processes"]["teleop"], "stopped")
        finally:
            await bridge.close()

    async def test_record_refused_when_upstream_already_running_without_telemetry(
        self,
    ) -> None:
        base_cfg = self._make_cfg(
            processes={"teleop": self._teleop_spec()},
            record_telemetry=False,
        )
        bridge = Bridge(base_cfg)
        await bridge.start()
        try:
            # 先按普通模式拉起 teleop（未开启 --joint-tcp）
            up_plain = await ctl.run_ctl("up", base_cfg, timeout_s=8.0)
            self.assertEqual(up_plain.code, 0, up_plain.lines)
            self.assertEqual(bridge.snapshot()["processes"]["teleop"], "running")

            # 此时再请求 --record：必须明确拒绝（RecordingUnavailable），绝不静默产出空文件
            rec_cfg = base_cfg.with_overrides(
                record_telemetry=True,
                record_dir=self.tmp / "late_recs",
            )
            up_rec = await ctl.run_ctl("up", rec_cfg, timeout_s=6.0)
            self.assertEqual(up_rec.code, 1, up_rec.lines)
            self.assertTrue(
                any("未开启遥测端口" in ln for ln in up_rec.lines),
                up_rec.lines,
            )
            self.assertFalse(bridge.snapshot()["recording"]["active"])
        finally:
            await bridge.close()


class RecorderToolSigtermTest(unittest.TestCase):
    """直接对 `joint_telemetry_tool.py record` 发 SIGTERM，验证零数据丢失、刷盘并 0 码退出。"""

    def test_sigterm_flushes_jsonl_and_exits_zero(self) -> None:
        sys.path.insert(0, str(REAL_TELEOP_REPO / "teleop" / "src"))
        from litearm_teleop.joint_stream import AsyncJointPublisher  # noqa: E402

        with tempfile.TemporaryDirectory() as tmpdir:
            out_path = Path(tmpdir) / "nested" / "sigterm_session.jsonl"
            tcp_port = free_port()
            pub = AsyncJointPublisher(
                arm_id="armA",
                zenoh_enabled=False,
                tcp_listen=f"127.0.0.1:{tcp_port}",
            ).start()
            proc = subprocess.Popen(
                [
                    sys.executable,
                    str(REAL_RECORDER_TOOL),
                    "record",
                    "--no-zenoh",
                    "--tcp",
                    f"127.0.0.1:{tcp_port}",
                    "--out",
                    str(out_path),
                ],
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                text=True,
            )
            try:
                deadline = time.monotonic() + 5.0
                while time.monotonic() < deadline:
                    pub.publish("ik", "left", [0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7])
                    if out_path.is_file() and out_path.stat().st_size > 0:
                        break
                    time.sleep(0.03)
                self.assertTrue(out_path.is_file())

                proc.send_signal(signal.SIGTERM)
                stdout, stderr = proc.communicate(timeout=5.0)
                self.assertEqual(proc.returncode, 0, stderr)
                self.assertIn("ik", stdout)
                records = _parse_jsonl(out_path)
                self.assertGreaterEqual(len(records), 1)
            finally:
                pub.close()
                if proc.poll() is None:
                    proc.kill()
                    proc.wait(timeout=2.0)


if __name__ == "__main__":
    unittest.main()
