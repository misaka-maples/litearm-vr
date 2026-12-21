"""多路实时关节角遥测协议、非阻塞有界异步发布器、订阅端与跨机时间轴对齐。

纯标准库实现（延迟按需 import `zenoh`）：
  - 不依赖 ROS2；未装 `eclipse-zenoh` 时自动降级到本地 TCP JSON 行流 / 文件 / 回调。
  - 控制线程调用 `publish()` 只做轻量校验与有界环形队列入队（微秒级，不做 JSON
    序列化、不做网络 I/O）；队列满时丢最旧帧并递增 `dropped`，慢订阅者绝不阻塞控制环。
  - TCP 广播对每个订阅连接均使用非阻塞 socket + 整行有界缓冲，单个慢客户端既不阻塞
    其它客户端，也不会产生半行 JSON 粘包损坏。
  - 有效性硬约束：`valid=False`（未激活/过期/断连/故障/发送失败）时 `q` 强制置 `None`，
    结构上杜绝拿旧缓存关节角冒充新反馈。
"""
from __future__ import annotations

from collections import deque
import json
import math
import queue
import select
import signal
import socket
import threading
import time
from typing import Any, Callable, Dict, Iterable, List, Optional, Sequence, Tuple

SCHEMA_VERSION = 1
PREFIX = "litearm/v4"
DEFAULT_ARM_ID = "armA"
JOINTS_CHANNEL = "vr_joints"
DEFAULT_ZENOH_MODE = "peer"
DEFAULT_ZENOH_CONNECT = ("tcp/127.0.0.1:7447",)

STREAM_IK = "ik"
STREAM_SIM_CURRENT = "sim_current"
STREAM_SIM_COMMAND = "sim_command"
STREAM_FOLLOW_COMMAND = "follow_command"
STREAM_REAL_MEASURED = "real_measured"

FOUR_STREAMS = (
    STREAM_IK,
    STREAM_SIM_CURRENT,
    STREAM_SIM_COMMAND,
    STREAM_REAL_MEASURED,
)
ALL_STREAMS = (
    STREAM_IK,
    STREAM_SIM_CURRENT,
    STREAM_SIM_COMMAND,
    STREAM_FOLLOW_COMMAND,
    STREAM_REAL_MEASURED,
)
TELEOP_STREAMS = (STREAM_IK, STREAM_SIM_CURRENT, STREAM_SIM_COMMAND)

JOINT_NAMES = ("J1", "J2", "J3", "J4", "J5", "J6", "J7")

DEFAULT_QUEUE_SIZE = 512
DEFAULT_CLIENT_LINE_LIMIT = 128


def joints_topic(arm_id: str = DEFAULT_ARM_ID, prefix: str = PREFIX) -> str:
    """Zenoh 实时关节角话题：`litearm/v4/{arm_id}/vr_joints`。"""
    return f"{prefix}/{arm_id}/{JOINTS_CHANNEL}"


def parse_endpoints(value: Any) -> Tuple[str, ...]:
    """端点字符串 / 序列 → tuple（兼容 None / 逗号分隔 / 列表）。"""
    if value is None:
        return ()
    items = [value] if isinstance(value, str) else list(value)
    out: List[str] = []
    for item in items:
        for part in str(item).split(","):
            part = part.strip()
            if part and part.lower() != "none":
                out.append(part)
    return tuple(out)


def parse_host_port(value: Any, default_port: int = 9101) -> Tuple[str, int]:
    """`'host:port'` 或 `(host, port)` → `(host, int(port))`。"""
    if isinstance(value, (tuple, list)) and len(value) == 2:
        return (str(value[0]), int(value[1]))
    raw = str(value or "").strip()
    if not raw:
        raise ValueError("empty host:port")
    if raw.startswith("["):
        host, _, rest = raw[1:].partition("]")
        port_s = rest.lstrip(":")
        return (host, int(port_s) if port_s else default_port)
    if ":" in raw:
        host, _, port_s = raw.rpartition(":")
        return (host or "0.0.0.0", int(port_s) if port_s else default_port)
    return (raw, default_port)


def _read_boot_id() -> str:
    """读取本机内核 boot_id（同一物理机上的多进程拥有相同的 boot_id 与单调时钟域）。"""
    try:
        with open("/proc/sys/kernel/random/boot_id", "r", encoding="utf-8") as f:
            raw = f.read().strip().replace("-", "")
            if raw:
                return raw[:12]
    except OSError:
        pass
    return socket.gethostname()[:16] or "local"


BOOT_ID = _read_boot_id()


class ClockAnchor:
    """单调时钟与墙钟锚点：由单调时钟推导墙钟，消除同进程内的 NTP 跳变抖动。"""

    def __init__(self) -> None:
        self.mono0_ns = time.monotonic_ns()
        self.wall0_ns = time.time_ns()

    def wall_from_mono_ns(self, mono_ns: int) -> int:
        return self.wall0_ns + (int(mono_ns) - self.mono0_ns)


def mono_s_to_ns(mono_s: float) -> int:
    return int(round(float(mono_s) * 1_000_000_000))


def validate_q7(q: Any) -> Optional[List[float]]:
    """校验并归一化 7 轴关节角（rad）；长度非 7 或含非有限值时返回 None。"""
    if q is None:
        return None
    try:
        vals = [float(x) for x in q]
    except (TypeError, ValueError):
        return None
    if len(vals) != 7 or not all(math.isfinite(x) for x in vals):
        return None
    return [round(x, 6) for x in vals]


def validate_record(rec: Any) -> bool:
    """校验一条反序列化后的关节流消息是否符合契约。"""
    if not isinstance(rec, dict):
        return False
    if rec.get("stream") not in ALL_STREAMS:
        return False
    if not isinstance(rec.get("arm"), str) or not rec["arm"]:
        return False
    if not isinstance(rec.get("seq"), int) or rec["seq"] < 1:
        return False
    if not isinstance(rec.get("ts_mono_ns"), int):
        return False
    if not isinstance(rec.get("valid"), bool):
        return False
    if rec["valid"]:
        return validate_q7(rec.get("q")) is not None
    return rec.get("q") is None


class _TcpClientSink:
    """单个非阻塞 TCP 订阅客户端：整行排队，绝不拼接半行 JSON。"""

    __slots__ = ("sock", "addr", "current", "lines", "_max_lines")

    def __init__(self, sock: socket.socket, addr: Any, max_lines: int) -> None:
        self.sock = sock
        self.addr = addr
        self.current: bytes = b""
        self.lines: deque[bytes] = deque()
        self._max_lines = max(4, int(max_lines))

    def enqueue(self, line: bytes) -> int:
        dropped = 0
        if len(self.lines) >= self._max_lines:
            self.lines.popleft()
            dropped = 1
        self.lines.append(line)
        return dropped

    def flush(self) -> bool:
        """尽力非阻塞写出；返回 False 表示连接已断开需移除。"""
        while self.current or self.lines:
            if not self.current:
                self.current = self.lines.popleft()
            try:
                sent = self.sock.send(self.current)
            except BlockingIOError:
                return True
            except OSError:
                return False
            if sent <= 0:
                return False
            self.current = self.current[sent:]
        return True

    def close(self) -> None:
        try:
            self.sock.close()
        except OSError:
            pass


class AsyncJointPublisher:
    """多路关节角非阻塞有界异步发布器（Zenoh + 可选本地 TCP 行流 + 可选文件/回调）。"""

    def __init__(
        self,
        *,
        arm_id: str = DEFAULT_ARM_ID,
        prefix: str = PREFIX,
        queue_size: int = DEFAULT_QUEUE_SIZE,
        zenoh_enabled: bool = True,
        zenoh_session: Any = None,
        zenoh_mode: str = DEFAULT_ZENOH_MODE,
        zenoh_connect: Any = DEFAULT_ZENOH_CONNECT,
        zenoh_listen: Any = (),
        tcp_listen: Optional[str] = None,
        client_line_limit: int = DEFAULT_CLIENT_LINE_LIMIT,
        jsonl_path: Optional[str] = None,
        on_sample: Optional[Callable[[Dict[str, Any]], None]] = None,
        boot_id: Optional[str] = None,
    ) -> None:
        if int(queue_size) < 4:
            raise ValueError(f"queue_size must be >= 4, got {queue_size!r}")
        self.arm_id = str(arm_id or DEFAULT_ARM_ID)
        self.prefix = str(prefix or PREFIX)
        self._maxsize = int(queue_size)
        self._zenoh_enabled = bool(zenoh_enabled)
        self._external_session = zenoh_session
        self._zenoh_session: Any = zenoh_session
        self._owns_session = False
        self._zenoh_mode = str(zenoh_mode or DEFAULT_ZENOH_MODE)
        self._zenoh_connect = parse_endpoints(zenoh_connect)
        self._zenoh_listen = parse_endpoints(zenoh_listen)
        self._zenoh_pubs: Dict[str, Any] = {}
        self._zenoh_encoding: Any = None
        self.zenoh_error: Optional[str] = None

        self._tcp_spec = tcp_listen
        self._tcp_srv: Optional[socket.socket] = None
        self._tcp_addr: Optional[Tuple[str, int]] = None
        self._tcp_clients: List[_TcpClientSink] = []
        self._client_line_limit = max(4, int(client_line_limit))

        self._jsonl_path = jsonl_path
        self._jsonl_file = None
        self._on_sample = on_sample
        self._boot_id = str(boot_id or BOOT_ID)
        self._clock = ClockAnchor()

        self._lock = threading.Lock()
        self._ring: deque[Dict[str, Any]] = deque()
        self._seq: Dict[Tuple[str, str], int] = {}
        self._dropped_total = 0

        self._wakeup = threading.Event()
        self._stop_evt = threading.Event()
        self._thread: Optional[threading.Thread] = None

        self.published_count = 0
        self.publish_errors = 0
        self.tcp_client_drops = 0

    @property
    def dropped_count(self) -> int:
        with self._lock:
            return self._dropped_total

    @property
    def tcp_address(self) -> Optional[Tuple[str, int]]:
        return self._tcp_addr

    def set_zenoh_session(self, session: Any) -> None:
        """注入外部已打开的 Zenoh 会话（如 teleop 的 ZenohFrameSource._session）。"""
        self._external_session = session
        self._zenoh_session = session
        self._owns_session = False

    def detach_zenoh(self) -> None:
        """在外部借用的 Zenoh 会话关闭前安全解绑发布者。"""
        for pub in list(self._zenoh_pubs.values()):
            try:
                pub.undeclare()
            except Exception:  # noqa: BLE001
                pass
        self._zenoh_pubs.clear()
        if not self._owns_session:
            self._zenoh_session = None
            self._external_session = None

    def start(self) -> "AsyncJointPublisher":
        """启动后台发布线程与可选的 TCP/Zenoh/文件后端。幂等。"""
        if self._thread is not None:
            return self
        self._stop_evt.clear()

        if self._jsonl_path:
            self._jsonl_file = open(self._jsonl_path, "w", encoding="utf-8")

        if self._tcp_spec:
            host, port = parse_host_port(self._tcp_spec)
            srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            srv.bind((host, port))
            srv.listen(16)
            srv.setblocking(False)
            self._tcp_srv = srv
            sockname = srv.getsockname()
            self._tcp_addr = (str(sockname[0]), int(sockname[1]))

        if self._zenoh_enabled and self._zenoh_session is None:
            self._open_zenoh()

        self._thread = threading.Thread(
            target=self._worker_loop, name="joint-stream-pub", daemon=True
        )
        self._thread.start()
        return self

    def _open_zenoh(self) -> None:
        try:
            import zenoh
        except ImportError as exc:
            self.zenoh_error = f"ImportError: {exc}"
            return

        cfg = zenoh.Config()
        cfg.insert_json5("mode", json.dumps(self._zenoh_mode))
        if self._zenoh_connect:
            cfg.insert_json5("connect/endpoints", json.dumps(list(self._zenoh_connect)))
            cfg.insert_json5("scouting/multicast/enabled", "false")
            cfg.insert_json5("scouting/gossip/enabled", "false")
        if self._zenoh_listen:
            cfg.insert_json5("listen/endpoints", json.dumps(list(self._zenoh_listen)))

        prev_sigint = None
        if threading.current_thread() is threading.main_thread():
            try:
                prev_sigint = signal.getsignal(signal.SIGINT)
            except ValueError:
                prev_sigint = None
        try:
            self._zenoh_session = zenoh.open(cfg)
            self._owns_session = True
            self._zenoh_encoding = getattr(
                getattr(zenoh, "Encoding", None), "APPLICATION_JSON", None
            )
        except Exception as exc:  # noqa: BLE001
            self.zenoh_error = f"{type(exc).__name__}: {exc}"
            self._zenoh_session = None
            self._owns_session = False
        finally:
            if prev_sigint is not None:
                try:
                    signal.signal(signal.SIGINT, prev_sigint)
                except ValueError:
                    pass

    def close(self) -> None:
        """排空尾部缓冲、关闭后台线程与网络句柄。幂等。"""
        thread, self._thread = self._thread, None
        self._stop_evt.set()
        self._wakeup.set()
        if thread is not None and thread.is_alive() and thread is not threading.current_thread():
            thread.join(timeout=1.5)

        for client in self._tcp_clients:
            client.close()
        self._tcp_clients.clear()

        srv, self._tcp_srv = self._tcp_srv, None
        self._tcp_addr = None
        if srv is not None:
            try:
                srv.close()
            except OSError:
                pass

        for pub in self._zenoh_pubs.values():
            try:
                pub.undeclare()
            except Exception:  # noqa: BLE001
                pass
        self._zenoh_pubs.clear()

        session, self._zenoh_session = self._zenoh_session, None
        if self._owns_session and session is not None:
            self._owns_session = False
            try:
                session.close()
            except Exception:  # noqa: BLE001
                pass

        zf, self._jsonl_file = self._jsonl_file, None
        if zf is not None:
            try:
                zf.flush()
                zf.close()
            except OSError:
                pass

    stop = close

    def next_seq(self, stream: str, arm: str) -> int:
        """预先分配单调递增序号（供下发前把同一个 seq 写进下游 TCP 命令）。"""
        key = (str(arm), str(stream))
        with self._lock:
            seq = self._seq.get(key, 0) + 1
            self._seq[key] = seq
            return seq

    def publish(
        self,
        stream: str,
        arm: str,
        q: Any = None,
        *,
        valid: bool = True,
        state: str = "ok",
        arm_id: Optional[str] = None,
        seq: Optional[int] = None,
        ts_mono_ns: Optional[int] = None,
        ts_s: Optional[float] = None,
        ts_kind: str = "source",
        upstream_seq: Optional[int] = None,
        hw_seq: Optional[int] = None,
        peer_boot_id: Optional[str] = None,
        peer_offset_ns: Optional[int] = None,
        meta: Optional[Dict[str, Any]] = None,
    ) -> int:
        """控制线程非阻塞发布入口（微秒级，永不阻塞 I/O）。返回本帧 seq。"""
        if stream not in ALL_STREAMS:
            raise ValueError(f"unknown stream {stream!r}")
        arm_str = str(arm)
        if not arm_str:
            raise ValueError("arm must be non-empty ('left' or 'right')")

        if ts_mono_ns is None:
            ts_mono_ns = (
                mono_s_to_ns(ts_s) if ts_s is not None else time.monotonic_ns()
            )
        else:
            ts_mono_ns = int(ts_mono_ns)
        ts_wall_ns = self._clock.wall_from_mono_ns(ts_mono_ns)

        # 硬门禁：任何无效态或非法 7 轴数组一律置 valid=False, q=None，绝不透出缓存旧值
        q7 = validate_q7(q) if valid else None
        is_valid = bool(valid) and (q7 is not None)
        if not is_valid:
            q7 = None

        key = (arm_str, stream)
        resolved_arm_id = str(arm_id or self.arm_id)
        with self._lock:
            if seq is None:
                cur_seq = self._seq.get(key, 0) + 1
                self._seq[key] = cur_seq
            else:
                cur_seq = int(seq)
                if cur_seq > self._seq.get(key, 0):
                    self._seq[key] = cur_seq

            if len(self._ring) >= self._maxsize:
                self._ring.popleft()
                self._dropped_total += 1
            dropped_now = self._dropped_total

            rec: Dict[str, Any] = {
                "v": SCHEMA_VERSION,
                "stream": stream,
                "arm": arm_str,
                "arm_id": resolved_arm_id,
                "seq": cur_seq,
                "ts_mono_ns": ts_mono_ns,
                "ts_wall_ns": ts_wall_ns,
                "ts_kind": ts_kind,
                "boot_id": self._boot_id,
                "valid": is_valid,
                "state": str(state),
                "q": q7,
                "dropped": dropped_now,
            }
            if upstream_seq is not None:
                rec["upstream_seq"] = int(upstream_seq)
            if hw_seq is not None:
                rec["hw_seq"] = int(hw_seq)
            if peer_boot_id is not None and peer_offset_ns is not None:
                rec["peer_boot_id"] = str(peer_boot_id)
                rec["peer_offset_ns"] = int(peer_offset_ns)
            if meta:
                rec["meta"] = dict(meta)

            self._ring.append(rec)

        self._wakeup.set()
        return cur_seq

    # ---- 后台发送线程 ----
    def _accept_tcp_clients(self) -> None:
        srv = self._tcp_srv
        if srv is None:
            return
        while True:
            try:
                conn, addr = srv.accept()
            except BlockingIOError:
                break
            except OSError:
                break
            try:
                conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                conn.setblocking(False)
            except OSError:
                conn.close()
                continue
            self._tcp_clients.append(
                _TcpClientSink(conn, addr, self._client_line_limit)
            )

    def _flush_pending_tcp(self) -> None:
        if not self._tcp_clients:
            return
        alive: List[_TcpClientSink] = []
        for client in self._tcp_clients:
            if client.flush():
                alive.append(client)
            else:
                client.close()
        self._tcp_clients = alive

    def _zenoh_put(self, arm_id: str, payload: bytes) -> None:
        session = self._zenoh_session
        if session is None:
            return
        topic = joints_topic(arm_id, self.prefix)
        pub = self._zenoh_pubs.get(topic)
        if pub is None:
            try:
                pub = session.declare_publisher(topic)
                self._zenoh_pubs[topic] = pub
            except Exception:  # noqa: BLE001
                self.publish_errors += 1
                return
        try:
            if self._zenoh_encoding is not None:
                pub.put(payload, encoding=self._zenoh_encoding)
            else:
                pub.put(payload)
        except Exception:  # noqa: BLE001
            self.publish_errors += 1

    def _drain_once(self) -> int:
        self._accept_tcp_clients()
        with self._lock:
            if not self._ring:
                batch = []
            else:
                batch = list(self._ring)
                self._ring.clear()

        if not batch:
            self._flush_pending_tcp()
            return 0

        for rec in batch:
            text = json.dumps(rec, separators=(",", ":"))
            payload = text.encode("utf-8")
            line = payload + b"\n"

            self._zenoh_put(rec["arm_id"], payload)

            if self._tcp_clients:
                alive: List[_TcpClientSink] = []
                for client in self._tcp_clients:
                    self.tcp_client_drops += client.enqueue(line)
                    if client.flush():
                        alive.append(client)
                    else:
                        client.close()
                self._tcp_clients = alive

            if self._jsonl_file is not None:
                try:
                    self._jsonl_file.write(text + "\n")
                except OSError:
                    pass

            if self._on_sample is not None:
                try:
                    self._on_sample(rec)
                except Exception:  # noqa: BLE001
                    pass

            self.published_count += 1

        if self._jsonl_file is not None:
            try:
                self._jsonl_file.flush()
            except OSError:
                pass
        return len(batch)

    def _worker_loop(self) -> None:
        while not self._stop_evt.is_set():
            self._wakeup.wait(0.02)
            self._wakeup.clear()
            self._drain_once()
        # 退出前做最后一次快速排空
        self._drain_once()


def start_joint_publisher_from_args(
    args: Any,
    *,
    default_arm_id: str = DEFAULT_ARM_ID,
    log_prefix: str = "[真机]",
) -> Optional[AsyncJointPublisher]:
    """根据通用 CLI 参数构造并启动 AsyncJointPublisher；关闭或无输出端点时返回 None。"""
    if getattr(args, "no_telemetry", False):
        return None
    zenoh_ep = (getattr(args, "telemetry_zenoh", "") or "").strip()
    use_zenoh = bool(zenoh_ep and zenoh_ep.lower() != "none")
    tcp_listen = getattr(args, "telemetry_tcp", None)
    if not (use_zenoh or tcp_listen):
        return None
    eff_arm_id = getattr(args, "arm_id", None) or default_arm_id
    joint_pub = AsyncJointPublisher(
        arm_id=eff_arm_id,
        zenoh_enabled=use_zenoh,
        zenoh_mode=getattr(args, "telemetry_zenoh_mode", DEFAULT_ZENOH_MODE),
        zenoh_connect=zenoh_ep if use_zenoh else (),
        tcp_listen=tcp_listen,
    ).start()
    notes = []
    if use_zenoh:
        notes.append(f"zenoh={joints_topic(eff_arm_id)}")
    if joint_pub.tcp_address:
        notes.append(f"tcp={joint_pub.tcp_address[0]}:{joint_pub.tcp_address[1]}")
    print(f"{log_prefix} 关节角实时发布已启动（{'，'.join(notes)}）", flush=True)
    return joint_pub


class TimelineAligner:
    """将同机或跨主机的多路关节流对齐到同一单调时间轴（秒）。

    规则：
      1. 相同 `boot_id`（同一台物理机上的 teleop 与 follow）：共享 Linux 内核
         `CLOCK_MONOTONIC`，直接用 `ts_mono_ns` 相减，零时钟漂移。
      2. 不同 `boot_id`（跨主机部署）：绝不裸减不同机器的 `ts_mono_ns`！
         优先采用 TCP 往返测得的 `peer_offset_ns = ref_mono_ns - peer_mono_ns`；
         若尚未测到 RTT 偏移，则回退到各自主机的 `(ts_wall_ns - ts_mono_ns)` 墙钟锚点对齐。
    """

    def __init__(self) -> None:
        self.ref_boot_id: Optional[str] = None
        self._origin_ref_ns: Optional[int] = None
        self._wall_minus_mono: Dict[str, int] = {}
        # (from_boot_id, to_boot_id) -> to_mono_ns - from_mono_ns
        self._pair_offsets: Dict[Tuple[str, str], int] = {}

    def observe(self, rec: Dict[str, Any]) -> None:
        boot = str(rec.get("boot_id") or "local")
        mono = int(rec["ts_mono_ns"])
        wall = int(rec.get("ts_wall_ns", mono))
        if boot not in self._wall_minus_mono:
            self._wall_minus_mono[boot] = wall - mono

        if self.ref_boot_id is None:
            self.ref_boot_id = boot
        elif (
            rec.get("stream") in TELEOP_STREAMS
            and self.ref_boot_id != boot
            and self._origin_ref_ns is None
        ):
            self.ref_boot_id = boot

        peer_boot = rec.get("peer_boot_id")
        peer_off = rec.get("peer_offset_ns")
        if peer_boot and isinstance(peer_off, int) and peer_boot != boot:
            # rec 产生方的 peer_offset_ns 定义为: boot_mono_ns - peer_mono_ns
            self._pair_offsets[(str(peer_boot), boot)] = int(peer_off)
            self._pair_offsets[(boot, str(peer_boot))] = -int(peer_off)

    def to_ref_mono_ns(self, rec: Dict[str, Any]) -> int:
        self.observe(rec)
        boot = str(rec.get("boot_id") or "local")
        mono = int(rec["ts_mono_ns"])
        ref = self.ref_boot_id or boot
        if boot == ref:
            aligned = mono
        elif (boot, ref) in self._pair_offsets:
            aligned = mono + self._pair_offsets[(boot, ref)]
        else:
            # 墙钟回退：other_wall = mono + (other_wall - other_mono)
            # aligned_ref_mono = other_wall - (ref_wall - ref_mono)
            other_w2m = self._wall_minus_mono.get(boot, 0)
            ref_w2m = self._wall_minus_mono.get(ref, other_w2m)
            aligned = mono + other_w2m - ref_w2m
        if self._origin_ref_ns is None:
            self._origin_ref_ns = aligned
        return aligned

    def align_s(self, rec: Dict[str, Any]) -> float:
        """返回对齐到参考时间轴后的相对秒数（首帧为 0.0s）。"""
        aligned = self.to_ref_mono_ns(rec)
        assert self._origin_ref_ns is not None
        return (aligned - self._origin_ref_ns) * 1e-9

    def prepare_batch(self, records: Iterable[Dict[str, Any]]) -> None:
        """离线批处理预扫描：先收集全部跨机时钟偏移与最小起点，使时间轴严格从 0 开始。"""
        items = list(records)
        for rec in items:
            if rec.get("stream") in TELEOP_STREAMS and rec.get("boot_id"):
                self.ref_boot_id = str(rec["boot_id"])
                break
        for rec in items:
            self.observe(rec)
        self._origin_ref_ns = None
        min_ns: Optional[int] = None
        for rec in items:
            val = self.to_ref_mono_ns(rec)
            if min_ns is None or val < min_ns:
                min_ns = val
        self._origin_ref_ns = min_ns


class StreamTracker:
    """按 `(arm, stream)` 统计帧率、跳号缺帧、过期/断连区间与丢帧数。"""

    def __init__(self) -> None:
        self.aligner = TimelineAligner()
        self.stats: Dict[Tuple[str, str], Dict[str, Any]] = {}

    def add(self, rec: Dict[str, Any]) -> float:
        t_s = self.aligner.align_s(rec)
        key = (str(rec["arm"]), str(rec["stream"]))
        st = self.stats.get(key)
        seq = int(rec["seq"])
        valid = bool(rec.get("valid"))
        state = str(rec.get("state", ""))
        dropped = int(rec.get("dropped", 0))

        if st is None:
            st = {
                "count": 0,
                "valid_count": 0,
                "invalid_count": 0,
                "missing_frames": 0,
                "gaps": [],            # [(t_prev, t_curr, missing)]
                "invalid_events": [],  # [(t_s, state)]
                "first_t": t_s,
                "last_t": t_s,
                "last_seq": None,
                "last_q": None,
                "last_valid": valid,
                "last_state": state,
                "publisher_dropped": dropped,
                "states": {},
            }
            self.stats[key] = st

        st["count"] += 1
        if valid:
            st["valid_count"] += 1
            st["last_q"] = rec.get("q")
        else:
            st["invalid_count"] += 1
            st["invalid_events"].append((t_s, state))

        st["states"][state] = st["states"].get(state, 0) + 1
        if st["last_seq"] is not None and seq > st["last_seq"] + 1:
            missing = seq - st["last_seq"] - 1
            st["missing_frames"] += missing
            st["gaps"].append((st["last_t"], t_s, missing))

        st["last_seq"] = seq
        st["last_t"] = t_s
        st["last_valid"] = valid
        st["last_state"] = state
        st["publisher_dropped"] = max(st["publisher_dropped"], dropped)
        return t_s

    def hz(self, arm: str, stream: str) -> float:
        st = self.stats.get((arm, stream))
        if not st or st["count"] < 2:
            return 0.0
        span = st["last_t"] - st["first_t"]
        return (st["count"] - 1) / span if span > 1e-6 else 0.0


class JointStreamSubscriber:
    """统一订阅端：支持 Zenoh、一个或多个 TCP 端点（自动重连），带去重与有界队列。"""

    def __init__(
        self,
        *,
        zenoh_keys: Sequence[str] = (f"{PREFIX}/*/vr_joints",),
        zenoh_enabled: bool = True,
        zenoh_mode: str = DEFAULT_ZENOH_MODE,
        zenoh_connect: Any = DEFAULT_ZENOH_CONNECT,
        zenoh_listen: Any = (),
        tcp_endpoints: Sequence[str] = (),
        queue_size: int = 2048,
    ) -> None:
        self._zenoh_keys = tuple(zenoh_keys)
        self._zenoh_enabled = bool(zenoh_enabled) and bool(self._zenoh_keys)
        self._zenoh_mode = str(zenoh_mode or DEFAULT_ZENOH_MODE)
        self._zenoh_connect = parse_endpoints(zenoh_connect)
        self._zenoh_listen = parse_endpoints(zenoh_listen)
        self._tcp_endpoints = [
            parse_host_port(ep) for ep in parse_endpoints(tcp_endpoints)
        ]

        self._queue: queue.Queue[Dict[str, Any]] = queue.Queue(
            maxsize=max(16, int(queue_size))
        )
        self._dedup_lock = threading.Lock()
        self._seen_ring: deque[Tuple[str, str, str, int]] = deque(maxlen=4096)
        self._seen_set: set = set()

        self._stop_evt = threading.Event()
        self._zenoh_session: Any = None
        self._zenoh_subs: List[Any] = []
        self._tcp_threads: List[threading.Thread] = []
        self.zenoh_error: Optional[str] = None
        self.received_count = 0
        self.dropped_count = 0

    def start(self) -> "JointStreamSubscriber":
        self._stop_evt.clear()
        if self._zenoh_enabled:
            self._start_zenoh()
        for host, port in self._tcp_endpoints:
            t = threading.Thread(
                target=self._tcp_reader,
                args=(host, port),
                name=f"joint-sub-tcp-{host}:{port}",
                daemon=True,
            )
            self._tcp_threads.append(t)
            t.start()
        return self

    def _start_zenoh(self) -> None:
        try:
            import zenoh
        except ImportError as exc:
            self.zenoh_error = f"ImportError: {exc}"
            return
        cfg = zenoh.Config()
        cfg.insert_json5("mode", json.dumps(self._zenoh_mode))
        if self._zenoh_connect:
            cfg.insert_json5("connect/endpoints", json.dumps(list(self._zenoh_connect)))
            cfg.insert_json5("scouting/multicast/enabled", "false")
            cfg.insert_json5("scouting/gossip/enabled", "false")
        if self._zenoh_listen:
            cfg.insert_json5("listen/endpoints", json.dumps(list(self._zenoh_listen)))

        prev_sigint = None
        if threading.current_thread() is threading.main_thread():
            try:
                prev_sigint = signal.getsignal(signal.SIGINT)
            except ValueError:
                prev_sigint = None
        try:
            self._zenoh_session = zenoh.open(cfg)
            for key in self._zenoh_keys:
                self._zenoh_subs.append(
                    self._zenoh_session.declare_subscriber(key, self._on_zenoh_sample)
                )
        except Exception as exc:  # noqa: BLE001
            self.zenoh_error = f"{type(exc).__name__}: {exc}"
            self._zenoh_session = None
        finally:
            if prev_sigint is not None:
                try:
                    signal.signal(signal.SIGINT, prev_sigint)
                except ValueError:
                    pass

    def _on_zenoh_sample(self, sample: Any) -> None:
        try:
            raw = bytes(sample.payload).decode("utf-8")
        except UnicodeDecodeError:
            return
        self._ingest_json(raw)

    def _tcp_reader(self, host: str, port: int) -> None:
        while not self._stop_evt.is_set():
            sock: Optional[socket.socket] = None
            try:
                sock = socket.create_connection((host, port), timeout=1.0)
                sock.settimeout(0.2)
                buf = b""
                while not self._stop_evt.is_set():
                    ready, _, _ = select.select([sock], [], [], 0.2)
                    if not ready:
                        continue
                    chunk = sock.recv(8192)
                    if not chunk:
                        break
                    buf += chunk
                    if len(buf) > 262144:
                        buf = b""
                        continue
                    while b"\n" in buf:
                        line, buf = buf.split(b"\n", 1)
                        if line.strip():
                            self._ingest_json(line.decode("utf-8", "replace"))
            except OSError:
                self._stop_evt.wait(0.15)
            finally:
                if sock is not None:
                    try:
                        sock.close()
                    except OSError:
                        pass

    def _ingest_json(self, raw: str) -> None:
        try:
            rec = json.loads(raw)
        except (ValueError, TypeError):
            return
        if not validate_record(rec):
            return
        dedup_key = (
            str(rec.get("boot_id", "")),
            str(rec["arm"]),
            str(rec["stream"]),
            int(rec["seq"]),
        )
        with self._dedup_lock:
            if dedup_key in self._seen_set:
                return
            if len(self._seen_ring) == self._seen_ring.maxlen:
                oldest = self._seen_ring.popleft()
                self._seen_set.discard(oldest)
            self._seen_ring.append(dedup_key)
            self._seen_set.add(dedup_key)
            self.received_count += 1

        try:
            self._queue.put_nowait(rec)
        except queue.Full:
            try:
                self._queue.get_nowait()
                self.dropped_count += 1
            except queue.Empty:
                pass
            try:
                self._queue.put_nowait(rec)
            except queue.Full:
                self.dropped_count += 1

    def recv(self, timeout: float = 0.2) -> Optional[Dict[str, Any]]:
        try:
            return self._queue.get(timeout=timeout)
        except queue.Empty:
            return None

    def close(self) -> None:
        self._stop_evt.set()
        for sub in self._zenoh_subs:
            try:
                sub.undeclare()
            except Exception:  # noqa: BLE001
                pass
        self._zenoh_subs.clear()
        session, self._zenoh_session = self._zenoh_session, None
        if session is not None:
            try:
                session.close()
            except Exception:  # noqa: BLE001
                pass
        for t in self._tcp_threads:
            if t.is_alive():
                t.join(timeout=1.0)
        self._tcp_threads.clear()

    stop = close
