#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""最小实时关节角订阅示例（不依赖 ROS2，支持 Zenoh 与本地 TCP 行流）。

可同时订阅遥操侧（ik / sim_current / sim_command）与跟随侧（follow_command / real_measured）：

  # 1) 默认经 Zenoh 订阅（连同机桥 127.0.0.1:7447，通配 litearm/v4/*/vr_joints）
  python3 teleop/scripts/joint_subscribe_example.py

  # 2) 纯 TCP 模式（无需安装 eclipse-zenoh，直连 teleop 与 follow 的广播端口）
  python3 teleop/scripts/joint_subscribe_example.py --no-zenoh \\
      --tcp 127.0.0.1:9101 --tcp 127.0.0.1:9102
"""
from __future__ import annotations

import argparse
import json
import os
import sys
import time

_SRC = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "src")
if _SRC not in sys.path and os.path.isdir(_SRC):
    sys.path.insert(0, _SRC)

from litearm_teleop.joint_stream import (  # noqa: E402
    ALL_STREAMS,
    DEFAULT_ZENOH_CONNECT,
    DEFAULT_ZENOH_MODE,
    PREFIX,
    JointStreamSubscriber,
    StreamTracker,
)


def _fmt_q(q) -> str:
    if q is None:
        return "[-- 无有效关节角 (null) --]"
    return "[" + ", ".join(f"{v:+.4f}" for v in q) + "]"


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description="LiteArm VR 多路关节角最小订阅示例")
    p.add_argument("--key", action="append", default=None,
                   help=f"Zenoh 订阅 key（默认 {PREFIX}/*/vr_joints，可重复）")
    p.add_argument("--zenoh-connect", default=",".join(DEFAULT_ZENOH_CONNECT),
                   help="Zenoh connect 端点（逗号分隔，默认 tcp/127.0.0.1:7447）")
    p.add_argument("--zenoh-listen", default="",
                   help="Zenoh listen 端点（默认空）")
    p.add_argument("--zenoh-mode", choices=["peer", "client"], default=DEFAULT_ZENOH_MODE)
    p.add_argument("--no-zenoh", action="store_true", help="禁用 Zenoh，仅使用 --tcp")
    p.add_argument("--tcp", action="append", default=[], metavar="HOST:PORT",
                   help="TCP JSON 行流端点（可重复，如 127.0.0.1:9101）")
    p.add_argument("--arm", choices=["left", "right"], default=None,
                   help="仅显示指定臂")
    p.add_argument("--raw", action="store_true", help="逐帧原样打印 JSON")
    p.add_argument("--interval", type=float, default=0.5,
                   help="汇总刷新间隔秒数（默认 0.5s；设 0 为逐帧打印）")
    p.add_argument("--duration", type=float, default=0.0,
                   help="运行指定秒数后自动退出（0=一直运行直到 Ctrl-C）")
    p.add_argument("--max-samples", type=int, default=0,
                   help="收满指定帧数后自动退出（0=不限）")
    return p


def main(argv=None) -> int:
    args = build_parser().parse_args(argv)
    keys = args.key or [f"{PREFIX}/*/vr_joints"]
    sub = JointStreamSubscriber(
        zenoh_keys=keys,
        zenoh_enabled=not args.no_zenoh,
        zenoh_mode=args.zenoh_mode,
        zenoh_connect=args.zenoh_connect,
        zenoh_listen=args.zenoh_listen,
        tcp_endpoints=args.tcp,
    ).start()

    if not args.no_zenoh and sub.zenoh_error and not args.tcp:
        print(f"[警告] Zenoh 未就绪 ({sub.zenoh_error})，且未指定 --tcp", file=sys.stderr)

    tracker = StreamTracker()
    started = time.monotonic()
    last_print = started
    accepted = 0

    try:
        while True:
            now = time.monotonic()
            if args.duration > 0 and (now - started) >= args.duration:
                break
            rec = sub.recv(timeout=0.1)
            if rec is not None:
                if args.arm and rec.get("arm") != args.arm:
                    continue
                accepted += 1
                t_s = tracker.add(rec)
                if args.raw:
                    print(json.dumps(rec, separators=(",", ":")), flush=True)
                elif args.interval <= 0:
                    print(
                        f"[{t_s:8.3f}s] {rec['arm']:5s} {rec['stream']:14s} "
                        f"seq={rec['seq']:6d} valid={str(rec['valid']):5s} "
                        f"state={rec['state']:12s} drop={rec.get('dropped', 0):4d} "
                        f"q={_fmt_q(rec.get('q'))}",
                        flush=True,
                    )
                if args.max_samples > 0 and accepted >= args.max_samples:
                    break

            now = time.monotonic()
            if not args.raw and args.interval > 0 and (now - last_print) >= args.interval:
                last_print = now
                if tracker.stats:
                    print(f"\n--- 关节流实时快照 (已收 {accepted} 帧, 订阅侧丢帧 {sub.dropped_count}) ---")
                    order = {name: idx for idx, name in enumerate(ALL_STREAMS)}
                    for (arm, stream), st in sorted(
                        tracker.stats.items(),
                        key=lambda kv: (kv[0][0], order.get(kv[0][1], 99)),
                    ):
                        hz = tracker.hz(arm, stream)
                        q_disp = _fmt_q(st["last_q"] if st["last_valid"] else None)
                        print(
                            f"  {arm:5s} | {stream:14s} | {hz:6.1f} Hz | "
                            f"seq={st['last_seq']:6d} | valid={str(st['last_valid']):5s} "
                            f"({st['last_state']:12s}) | 缺帧={st['missing_frames']:3d} "
                            f"发端丢帧={st['publisher_dropped']:3d} | {q_disp}",
                            flush=True,
                        )
    except KeyboardInterrupt:
        pass
    finally:
        sub.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
