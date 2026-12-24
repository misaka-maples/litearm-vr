#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""灵巧手常驻 CAN / CAN FD 服务（TCP + JSON），跑在灵巧手所在的工控机上。

与 `arm_follow_server_*.py` / `gripper_server.py` 同类：都在「链路最靠近硬件的一环」
——收指令、驱动电机。臂收 7 关节角流，夹爪收 close/open 边沿，灵巧手收 close/open
加左/右手。

底层统一通过 `linkerbot_adapter.py` 调用随包携带的 `linkerbot_hand` v1.2.0 与
`linkerbot_transport` v1.0.2（MIT），支持 `auto` 自动发现及全部 8 款机型
（L6 / O6 / L20Lite / L20 / O20 / L30 / O30 / A30）。
握拳动作默认两段式执行（先卷四指，延迟 `--thumb-delay` 后扣拇指），所有指令
共用一个后台队列串行执行（同一 CAN 总线不并发抢发），避免阻塞 TCP 收发线程。

协议（TCP，每行一条 JSON 文本）：
  {"cmd":"close","side":"left"}   左手握拳
  {"cmd":"open","side":"right"}   右手张开
  {"cmd":"ping"}                  探活，返回 {"ok":true,"cmd":"ping",...}

依赖：随包 `vendor/linkerbot_hand` + `vendor/linkerbot_transport`（可用
LINKERBOT_SDK 覆盖）及宿主机的 `python-can>=4.6.1,<5.0`。

用法（在灵巧手所在的工控机上）：
  python3 hand_server.py --can can0 --model auto --host 0.0.0.0 --port 9004

CAN 接口需先 up：
  # 经典 CAN（L6/O6 legacy, L20Lite, L20）
  sudo ip link set can0 type can bitrate 1000000 && sudo ip link set can0 up
  # CAN FD（O20, L30, O30, A30 及 HOP FD 模式）
  sudo ip link set can0 type can bitrate 1000000 dbitrate 5000000 fd on && sudo ip link set can0 up
"""
from __future__ import annotations

import argparse
import json
import queue
import socket
import sys
import threading
from typing import Any

from linkerbot_adapter import (
    LinkerbotHandAdapter,
    LinkerbotSdkError,
    SUPPORTED_MODELS,
)


def _parse_int_auto(raw: str) -> int:
    try:
        return int(raw, 0)
    except ValueError as exc:
        raise argparse.ArgumentTypeError(f"invalid integer: {raw!r}") from exc


class HandCanControl:
    """灵巧手控制队列：close/open + side 入队，后台 worker 串行调用 adapter。"""

    def __init__(
        self,
        can: str = "can0",
        model: str = "auto",
        transport: str = "auto",
        protocol: str = "auto",
        hop_request_id: int | None = None,
        thumb_delay_s: float = 0.35,
        command_timeout_s: float = 1.0,
        adapter: Any | None = None,
    ) -> None:
        self._can = can
        self._model = model
        self._adapter = (
            adapter
            if adapter is not None
            else LinkerbotHandAdapter(
                can=can,
                model=model,
                transport=transport,
                protocol=protocol,
                hop_request_id=hop_request_id,
                thumb_delay_s=thumb_delay_s,
                command_timeout_s=command_timeout_s,
            )
        )
        self._q: queue.Queue[tuple[str, str] | None] = queue.Queue()
        self._closed = False
        self._close_lock = threading.Lock()
        self._worker = threading.Thread(target=self._worker_loop, daemon=True)
        self._worker.start()

    def _worker_loop(self) -> None:
        while True:
            item = self._q.get()
            if item is None:
                self._q.task_done()
                return
            side, action = item
            name = "握拳" if action == "close" else "张开"
            try:
                resolved = self._adapter.execute(side, action)
                print(f"[灵巧手] {side} 手({resolved}){name}完成", flush=True)
            except Exception as e:  # noqa: BLE001
                print(f"[灵巧手] {side} 手{name}失败: {e}", flush=True)
            finally:
                self._q.task_done()

    def close(self, side: str) -> None:
        """握拳（入队，非阻塞）。"""
        self._q.put((side, "close"))

    def open(self, side: str) -> None:
        """张开（入队，非阻塞）。"""
        self._q.put((side, "open"))

    def status_info(self) -> dict[str, Any]:
        """返回 ping 附带的服务状态信息（向后兼容旧客户端）。"""
        connected = (
            self._adapter.connected_models()
            if hasattr(self._adapter, "connected_models")
            else {}
        )
        return {
            "can": getattr(self._adapter, "can", self._can),
            "model": getattr(self._adapter, "model", self._model),
            "connected": connected,
        }

    def shutdown(self) -> None:
        with self._close_lock:
            if self._closed:
                return
            self._closed = True
        self._q.put(None)
        self._worker.join(timeout=2.0)
        if hasattr(self._adapter, "close"):
            self._adapter.close()


class HandServer:
    """TCP + JSON 服务，把 close/open + side 转成 HandCanControl 的入队动作。"""

    def __init__(
        self,
        can: str = "can0",
        model: str = "auto",
        transport: str = "auto",
        protocol: str = "auto",
        hop_request_id: int | None = None,
        thumb_delay_s: float = 0.35,
        command_timeout_s: float = 1.0,
        adapter: Any | None = None,
    ) -> None:
        self._h = HandCanControl(
            can=can,
            model=model,
            transport=transport,
            protocol=protocol,
            hop_request_id=hop_request_id,
            thumb_delay_s=thumb_delay_s,
            command_timeout_s=command_timeout_s,
            adapter=adapter,
        )

    def handle(self, msg: Any) -> dict[str, Any]:
        if not isinstance(msg, dict):
            return {"ok": False, "error": "expected json object"}
        cmd = msg.get("cmd")
        if cmd in ("close", "open"):
            side = msg.get("side")
            if side not in ("left", "right"):
                return {"ok": False, "error": f"bad side {side!r}"}
            if cmd == "close":
                self._h.close(side)
            else:
                self._h.open(side)
            return {"ok": True, "cmd": cmd, "side": side}
        if cmd == "ping":
            resp: dict[str, Any] = {"ok": True, "cmd": cmd}
            resp.update(self._h.status_info())
            return resp
        return {"ok": False, "error": f"unknown cmd {cmd!r}"}

    def serve(self, host: str, port: int) -> None:
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as srv:
            srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            srv.bind((host, port))
            srv.listen(5)
            print(f"[灵巧手服务] 监听 {host}:{port}", flush=True)
            while True:
                conn, addr = srv.accept()
                print(f"[灵巧手服务] 客户端接入: {addr}", flush=True)
                threading.Thread(
                    target=self._serve_conn, args=(conn, addr), daemon=True
                ).start()

    def _serve_conn(self, conn: socket.socket, addr: Any) -> None:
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
                        resp: dict[str, Any] = {"ok": False, "error": "bad json"}
                    else:
                        try:
                            resp = self.handle(msg)
                        except Exception as e:  # noqa: BLE001
                            resp = {"ok": False, "error": repr(e)}
                    try:
                        conn.sendall((json.dumps(resp) + "\n").encode())
                    except OSError:
                        return
        print(f"[灵巧手服务] 客户端断开: {addr}", flush=True)

    def shutdown(self) -> None:
        self._h.shutdown()


def build_parser() -> argparse.ArgumentParser:
    models = ", ".join(("auto",) + SUPPORTED_MODELS)
    p = argparse.ArgumentParser(
        description="灵巧手常驻 CAN / CAN FD 服务（TCP + JSON）"
    )
    p.add_argument("--can", default="can0", help="CAN 接口（默认 can0）")
    p.add_argument(
        "--model",
        default="auto",
        help=f"灵巧手型号（默认 auto 自动发现；可选：{models}）",
    )
    p.add_argument(
        "--transport",
        default="auto",
        choices=["auto", "can", "can_fd"],
        help="总线传输模式（默认 auto 按机型/协议选择）",
    )
    p.add_argument(
        "--protocol",
        default="auto",
        choices=["auto", "legacy", "hop", "l30_z"],
        help="应用协议（默认 auto 按机型选择）",
    )
    p.add_argument(
        "--hop-request-id",
        type=_parse_int_auto,
        default=None,
        help="HOP 标准帧请求 ID（十进制或 0x 十六进制；A30 显式模式必填）",
    )
    p.add_argument(
        "--thumb-delay",
        type=float,
        default=0.35,
        help="握拳两段式拇指延迟秒数（0 = 同步发送；默认 0.35）",
    )
    p.add_argument(
        "--command-timeout",
        type=float,
        default=1.0,
        help="单次 SDK 命令下发/ACK 等待超时秒数（默认 1.0）",
    )
    p.add_argument("--host", default="0.0.0.0")
    p.add_argument("--port", type=int, default=9004)
    return p


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    try:
        server = HandServer(
            can=args.can,
            model=args.model,
            transport=args.transport,
            protocol=args.protocol,
            hop_request_id=args.hop_request_id,
            thumb_delay_s=args.thumb_delay,
            command_timeout_s=args.command_timeout,
        )
    except ValueError as exc:
        print(f"[灵巧手服务] 参数错误: {exc}", file=sys.stderr, flush=True)
        return 2
    except LinkerbotSdkError as exc:
        print(f"[灵巧手服务] SDK 不可用: {exc}", file=sys.stderr, flush=True)
        return 1

    try:
        server.serve(args.host, args.port)
    except KeyboardInterrupt:
        print("\n[灵巧手服务] 收到中断，退出", flush=True)
    finally:
        server.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
