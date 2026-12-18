"""配置：环境变量为底，命令行可覆盖。

命名与默认值见 docs/DESIGN.md 第 7 节。

两件事在这里定死，其余都从环境变量来：

* **上游在哪** —— 受管的上游是两个 submodule（teleop / follow），路径从 `__file__`
  推出来（`repo_root()`）。布局是仓库的一部分，不是"这台机器的特性"，所以默认值
  不进 env 文件；上游确实放在 submodule 之外时才用 `TELEOP_REPO` / `FOLLOW_REPO`
  指路，那是部署特性。
* **上游怎么起** —— 交给上游自己的启动脚本（teleop 的
  `launch/run_teleop_webxr.py`、follow 的 `run_*_server.sh`）。conda 环境、
  `litearm` SDK、ROS2、灵巧手 SDK 这些知识在上游那边只有一份，桥复制一份就是
  "手工能起、服务起不来"这类现场故障的源头。
  桥只管这台机器的特性：监听在哪、串口/CAN 口、正装还是侧装、接不接真机。
"""

from __future__ import annotations

import os
import shlex
import sys
from dataclasses import dataclass, field, replace
from pathlib import Path

from . import settings
from .protocol import DEFAULT_ARM_ID, PREFIX

__all__ = [
    "Config",
    "ProcessSpec",
    "SUBMODULES",
    "TELEOP_DIR",
    "FOLLOW_DIR",
    "TELEOP_RECORDER_SCRIPT",
    "RECORDER_PROCESS",
    "DEFAULT_TELEOP_TELEMETRY_TCP",
    "DEFAULT_FOLLOW_TELEMETRY_TCP",
    "KIND_TELEOP",
    "KIND_FOLLOW_STM32",
    "KIND_FOLLOW_SDK",
    "KIND_AGGREGATOR",
    "KIND_RECORDER",
    "KIND_CUSTOM",
    "repo_root",
    "parse_endpoint",
    "format_endpoint",
    "LEGACY_ENV_PREFIX",
    "VIEWERS",
    "replace_viewer",
    "option_value",
    "with_teleop_telemetry",
    "with_follow_telemetry",
    "build_recorder_spec",
]

# ── 环境变量的旧名字（metavr → teleop 改名留下的） ──────────────────────────
#
# 2026-10 之前桥管上游叫 metavr，现场那份 /etc/litearm-vr-bridge.env 里写的是
# `METAVR_*`。改名之后那些键会被**静默忽略**，而其中两个的"缺席"是会出事的：
#
#   * `METAVR_CMD=`（显式留空）的语义是"这个进程我不要"（见 `_build_processes`）；
#     忽略掉就回落到默认命令，把一个本该不托管 teleop 的真机现场把它拉起来。
#   * `METAVR_ARM_HOST=`（显式留空）的语义是"只跑仿真"；忽略掉就默认接真机。
#
# 所以旧名字**继续认**，并且记在 `Config.legacy_env` 里，由启动日志和 `--doctor`
# 提示迁移。新名字优先；两个都在时不告警（那是迁移途中的正常状态）。
LEGACY_ENV_PREFIX = "METAVR_"

# 前缀换了、但尾巴也变了的特例（不是简单的前缀替换）
_LEGACY_ALIASES = {"METAVR_PY": "TELEOP_SERVER_PY"}

DEFAULT_BRIDGE_HOST = "0.0.0.0"
DEFAULT_BRIDGE_PORT = 8765
DEFAULT_TELEOP_PORT = 8766
DEFAULT_FOLLOW_SERVER_PORT = 9001
DEFAULT_TELEOP_TELEMETRY_TCP = "127.0.0.1:9101"
DEFAULT_FOLLOW_TELEMETRY_TCP = "127.0.0.1:9102"
RECORDER_PROCESS = "telemetry_recorder"

# ── 上游 submodule 在仓库里的位置（见 .gitmodules） ─────────────────────────

SUBMODULE_DIR = "submodules"
TELEOP_DIR = f"{SUBMODULE_DIR}/litearm-vr-teleop"
FOLLOW_DIR = f"{SUBMODULE_DIR}/litearm-vr-follow"

# ⚠ teleop 仓 2026-10-15 重构：代码整体移进了 `teleop/` 子目录，启动脚本也从
#   `scripts/run_teleop_webxr.sh` 换成 `launch/run_teleop_webxr.py`。上游把环境准备
#   （找 metavr-arm 解释器、source ROS2、起 rviz、清残留进程、查端口）全收编进了那个
#   launcher，启动参数也从环境变量改成了命令行。所以桥**调它**，不再自己拼
#   `ws_echo_server.py` 的命令行 —— 那等于把上游的环境知识复制一份。
TELEOP_SUBDIR = "teleop"

# ⚠ 下面两组是**上游仓内**的相对路径，不是相对桥仓库的 —— 上游仓根由
# `_repo_dir()` 解析（`TELEOP_REPO` / `FOLLOW_REPO` 可覆写，默认取 submodule）。
TELEOP_LAUNCHER = f"{TELEOP_SUBDIR}/launch/run_teleop_webxr.py"
TELEOP_SCRIPT = f"{TELEOP_SUBDIR}/scripts/ws_echo_server.py"
TELEOP_RECORDER_SCRIPT = f"{TELEOP_SUBDIR}/scripts/joint_telemetry_tool.py"
FOLLOW_LAUNCHERS = {
    "stm32": "run_stm32_server.sh",
    "sdk": "run_sdk_server.sh",
}
FOLLOW_SCRIPTS = {
    "stm32": "arm_follow_server_stm32.py",
    "sdk": "arm_follow_server_sdk.py",
}

# `--doctor` 会挨个检查这两个 submodule 在不在、是哪个 commit、有没有被就地改过
SUBMODULES: tuple[str, ...] = (TELEOP_DIR, FOLLOW_DIR)

# 受管进程是哪一种上游：preflight 按它决定该去查什么（串口？CAN？conda 环境？）
KIND_TELEOP = "teleop"
KIND_FOLLOW_STM32 = "follow-stm32"
KIND_FOLLOW_SDK = "follow-sdk"
KIND_AGGREGATOR = "aggregator"
KIND_RECORDER = "recorder"
KIND_CUSTOM = "custom"

#: 状态汇总服务（`litearm-vr-follow/status_aggregator.py`）的默认发布频率由
#: follow.yaml 的 `aggregator.publish_hz` 决定；这里只在显式设了
#: `AGGREGATOR_PUBLISH_HZ` 时才覆盖它。0 = 不传，交给 follow.yaml。
DEFAULT_AGGREGATOR_LAUNCHER = "run_status_aggregator.sh"
DEFAULT_AGGREGATOR_SCRIPT = "status_aggregator.py"

# 上游 follow_server 的 --mode 默认是 jf（固件内伺服环 + 重力前馈，需板上固件 ≥ 1.9.0）；
# 桥默认与之保持一致，使 follow.yaml 的分级增益开箱生效。旧固件或换控制律用 FOLLOW_SERVER_CTRL_MODE 覆盖。
DEFAULT_FOLLOW_CTRL_MODE = "jf"

_SCHEMES = ("ws://", "wss://", "tcp://", "http://", "https://")


def parse_endpoint(value: str, default_port: int) -> tuple[str, int]:
    """把 `host:port` / `ws://host:port/path` 解析成 (host, port)。

    端口缺省时用 default_port；解析不出端口则抛 ValueError。
    """
    raw = (value or "").strip()
    for scheme in _SCHEMES:
        if raw.lower().startswith(scheme):
            raw = raw[len(scheme):]
            break
    raw = raw.split("/", 1)[0].strip()
    if not raw:
        raise ValueError(f"空地址: {value!r}")

    if raw.startswith("["):  # IPv6 字面量 [::1]:9001
        host, _, rest = raw[1:].partition("]")
        port_s = rest.lstrip(":")
        port = int(port_s) if port_s else default_port
        return host, port

    if ":" in raw:
        host, _, port_s = raw.rpartition(":")
        if not port_s:
            return host, default_port
        try:
            return host, int(port_s)
        except ValueError as exc:
            raise ValueError(f"端口非法: {value!r}") from exc
    return raw, default_port


def format_endpoint(host: str, port: int) -> str:
    return f"{host}:{port}"


def repo_root(start: Path | None = None) -> Path | None:
    """桥自己所在的仓库根 —— 上游 submodule 就在它下面。

    从 `__file__` 往上找第一个带 `.git` / `pyproject.toml` 的目录。以非 editable
    方式装进 site-packages 时找不到，那种情况下默认命令推导不出来（status 里会
    说明原因），用 BRIDGE_ROOT 指路，或者干脆用 `*_CMD` 自己写命令行。
    """
    here = (start or Path(__file__)).resolve()
    for parent in here.parents:
        if (parent / ".git").exists() or (parent / "pyproject.toml").is_file():
            return parent
    return None


@dataclass(frozen=True)
class ProcessSpec:
    """一个受管进程：名字 + 启动命令。"""

    name: str
    argv: tuple[str, ...]
    cwd: str | None = None
    env: dict[str, str] = field(default_factory=dict)
    # 这条命令属于哪一种上游；`*_CMD` 自定义的算 custom
    kind: str = KIND_CUSTOM
    # 已知仓库布局时，这条命令最终会跑到的那个 .py —— 参数对拍与硬件检查要看它
    # （命令本身是 `bash run_xxx.sh`，光看 argv 看不出是哪一版 follow_server）
    probe_script: str | None = None

    def label(self) -> str:
        """给人/界面看的一行。

        env 拼在前面：不然状态页和日志里只剩一条光秃秃的命令，看不出我们到底让它
        按什么参数跑、又额外带了什么环境。
        """
        env_part = " ".join(f"{k}={v}" for k, v in sorted(self.env.items()))
        cmd = " ".join(self.argv)
        return f"{env_part} {cmd}" if env_part else cmd


@dataclass(frozen=True)
class Config:
    # 头显连这里（只想服务头显 —— 上位机走 zenoh，不经过这个口）
    bridge_host: str = DEFAULT_BRIDGE_HOST
    bridge_port: int = DEFAULT_BRIDGE_PORT

    # 对内目标
    teleop_host: str = "127.0.0.1"
    teleop_port: int = DEFAULT_TELEOP_PORT
    follow_host: str = "127.0.0.1"
    follow_port: int = DEFAULT_FOLLOW_SERVER_PORT

    # 阈值与频率
    frame_warn_ms: float = 200.0
    frame_fallback_ms: float = 500.0
    status_hz: float = 10.0
    ping_hz: float = 4.0
    event_ttl_ms: float = 20_000.0
    forward_timeout_ms: float = 500.0
    fallback_enabled: bool = True

    # 真机状态来源（第 8 节待实测：实测前默认 follow_server）
    arm_source: str = "follow_server"

    # ── zenoh（对外接口：帧给 teleop、状态与动作给上位机） ──────────────────
    #
    # `arm_id` 是话题里那一段，**必须与 teleop / 上位机填的一致**；它同时决定了
    # 本服务与 `litearm-server` 在不在同一棵话题树上（都是 `litearm/v4/{arm}/...`）。
    zenoh_arm_id: str = DEFAULT_ARM_ID
    # peer：既连出去（router）也让别人连进来（teleop、以及同机的 ctl）
    zenoh_mode: str = "peer"
    # 听在这。默认全网卡，头显那台机器之外的 router 才连得进来；只想本机用就改 127.0.0.1
    zenoh_listen_endpoints: tuple[str, ...] = ("tcp/0.0.0.0:7447",)
    # 主动连谁。留空 = 只等对端连进来（现场通常由 zenoh-bridge-remote-api 反向连本机）
    zenoh_connect_endpoints: tuple[str, ...] = ()
    # 动作的应答上限（秒）。冷启动 teleop.start 要等端口 + 等上游，约 14s，别调小
    zenoh_reply_timeout_s: float = 20.0

    log_level: str = "INFO"
    log_format: str = "text"
    log_file: Path | None = None
    stop_processes_on_exit: bool = True

    # ── 这台机器的构型（config.schema 与快照的 `arm` 段读它们） ──────────────
    #
    # 这些是从环境变量折出来的**生效值**，不再单独存在于某处；`real_arm` 与
    # `processes` 是"最终会怎么做"，这里是"操作员怎么说的"。两者不一致时（比如
    # 没托管 teleop），页面上的配置面仍要能如实显示意图。
    teleop_real: bool = True
    teleop_side: bool = True          # 默认单臂水平侧装（origin/main 起的构型）
    #: 整机构型：single_side / single_upright / dual_side / dual_upright
    teleop_mount: str = "single_side"
    teleop_viewer: str = "gui"
    teleop_hand: bool = False
    teleop_gripper: bool = False
    follow_mode: str = "stm32"
    follow_ctrl_mode: str = DEFAULT_FOLLOW_CTRL_MODE
    follow_serial: str = "/dev/ttyACM0"
    follow_can: str = "can0"
    #: 这条臂那个夹爪的 CAN 口（空 = 这条臂没有夹爪）
    gripper_can: str = ""
    #: 夹爪服务端点（`host:port`）；空 = 没有夹爪
    gripper_endpoint: str = ""
    #: 单臂落在哪个槽（`left` / `right`）；双臂时空串（一条记录只能报一条臂）
    arm_side: str = "left"
    #: 显式指定的汇总发布频率；0 = 用 follow.yaml 的 aggregator.publish_hz
    aggregator_publish_hz: float = 0.0
    #: 汇总服务的 zenoh 端点（client 模式连桥的监听端点）
    aggregator_zenoh_endpoint: str = "tcp/127.0.0.1:7447"

    # 受管进程（M3）
    processes: dict[str, ProcessSpec] = field(default_factory=dict)
    process_log_dir: Path = Path("logs")

    # ── 会话遥测自动录制（up.sh --record / BRIDGE_RECORD） ───────────────────
    # 默认关闭：不启录制进程、不开额外 TCP 端口、不改上游默认启动参数。
    record_telemetry: bool = False
    record_dir: Path | None = None
    teleop_telemetry_tcp: str = DEFAULT_TELEOP_TELEMETRY_TCP
    follow_telemetry_tcp: str = DEFAULT_FOLLOW_TELEMETRY_TCP
    teleop_telemetry_tcp_explicit: bool = False
    follow_telemetry_tcp_explicit: bool = False
    recorder_cmd: tuple[str, ...] | None = None

    # 桥自己所在的仓库根（上游 submodule 在它下面）；推不出来时为 None
    repo_root: Path | None = None
    #: 上游仓库根（`config.schema` 的只读项 / 排障用）；没托管就是空串
    teleop_repo: str = ""
    follow_repo: str = ""

    # 这次从环境里认出来的遗留变量名（`METAVR_*`）；空 = 已迁干净。
    # 启动日志与 `--doctor` 靠它提示迁移，见 LEGACY_ENV_PREFIX 那段注释。
    legacy_env: tuple[str, ...] = ()

    # ── 配置覆盖层 / 臂映射记录（config.schema / arms.set） ──────────────────
    #
    # `overrides` 是**启动时已经套上**的覆盖层；`base_env` 是没折覆盖层之前的
    # 环境（运行中改 live 项时要从它重新算默认）。`*_path` 为 None = 这一版桥
    # 没有可写的配置文件（以非源码 / 非 systemd 方式起的时候）。
    overrides: dict[str, Any] = field(default_factory=dict)
    overrides_path: Path | None = None
    manifest_path: Path | None = None
    base_env: dict[str, str] | None = None

    @property
    def zenoh_listen(self) -> str:
        return ",".join(self.zenoh_listen_endpoints)

    @property
    def zenoh_connect(self) -> str:
        return ",".join(self.zenoh_connect_endpoints)

    @property
    def teleop_endpoint(self) -> str:
        return format_endpoint(self.teleop_host, self.teleop_port)

    @property
    def follow_endpoint(self) -> str:
        return format_endpoint(self.follow_host, self.follow_port)

    @property
    def teleop_url(self) -> str:
        return f"ws://{self.teleop_endpoint}/"

    @property
    def ping_interval_s(self) -> float:
        return 1.0 / max(self.ping_hz, 0.1)

    @property
    def real_arm(self) -> bool:
        """teleop 是不是接真机（`--real`）。

        `up.sh` 靠它决定"要不要先让人确认工作区无人、急停在手，再拉起上游"；
        自定义命令（`TELEOP_CMD`）里的 `--real` 也算数。
        """
        spec = self.processes.get("teleop")
        if spec is None:
            return False
        return spec.env.get("REAL") == "1" or "--real" in spec.argv

    def with_overrides(self, **kwargs: object) -> "Config":
        clean = {k: v for k, v in kwargs.items() if v is not None}
        return replace(self, **clean)  # type: ignore[arg-type]

    @classmethod
    def from_env(
        cls,
        env: dict[str, str] | None = None,
        *,
        overrides: dict[str, Any] | None = None,
        overrides_path: Path | None = None,
        manifest_path: Path | None = None,
    ) -> "Config":
        """环境变量为底，再压上覆盖层（`overrides.json`）。

        **显式传 `env` 时不读用户机器上的覆盖层** —— 用例与 `--print-config` 这类
        调用不该被某台开发机 `~/.config` 里的东西影响。生产入口（`env=None`）才
        默认读 `$XDG_CONFIG_HOME/litearm-vr-bridge/overrides.json`；也可以显式给
        `overrides` / `overrides_path`（运行中重建配置就走这条路）。

        `manifest_path` 同理：显式传的优先；`BRIDGE_MANIFEST_FILE` 在两种入口下都认
        （那是操作员明确写下的）；只有生产入口才会回落到 XDG 默认路径。
        """
        explicit = env is not None
        raw_env = dict(os.environ if env is None else env)

        if overrides is None:
            if overrides_path is None:
                # 显式设了 `BRIDGE_OVERRIDES_FILE` 就是"读这一份"（即便传了 env）；
                # 生产入口（env=None）才回落到 XDG 默认路径 —— 用例与 --print-config
                # 这类调用不该被某台开发机 ~/.config 里的东西影响。
                pointed = (raw_env.get("BRIDGE_OVERRIDES_FILE") or "").strip()
                if pointed:
                    overrides_path = Path(os.path.expanduser(pointed))
                elif not explicit:
                    overrides_path = settings.default_overrides_path(raw_env)
            overrides = (
                settings.load_overrides(overrides_path)
                if overrides_path is not None else {}
            )
        overrides = dict(overrides or {})
        merged = settings.apply_overrides_to_env(raw_env, overrides)

        e, legacy = _absorb_legacy_env(merged)

        host = _str(e, "BRIDGE_HOST", DEFAULT_BRIDGE_HOST)
        port = _int(e, "BRIDGE_PORT", DEFAULT_BRIDGE_PORT)

        teleop_host, teleop_port = parse_endpoint(
            _str(e, "TELEOP_ENDPOINT", f"127.0.0.1:{DEFAULT_TELEOP_PORT}"),
            DEFAULT_TELEOP_PORT,
        )
        follow_host, follow_port = parse_endpoint(
            _str(e, "FOLLOW_SERVER_ENDPOINT", f"127.0.0.1:{DEFAULT_FOLLOW_SERVER_PORT}"),
            DEFAULT_FOLLOW_SERVER_PORT,
        )
        follow_endpoint = format_endpoint(follow_host, follow_port)

        dual, single_upright = _mount_kind(e)
        dual_upright = dual and (
            _bool(e, "TELEOP_UPRIGHT", False)
            or _bool(e, "TELEOP_DUAL_UPRIGHT", False)
        )
        teleop_mount = (
            "dual_upright" if dual_upright
            else "dual_side" if dual
            else "single_upright" if single_upright
            else "single_side"
        )
        teleop_gripper = _bool(e, "TELEOP_GRIPPER", False)
        # 夹爪 CAN 口：显式写了 `GRIPPER_CAN` 就算"这条臂有夹爪"（汇总服务要轮询它，
        # 臂映射卡要显示它），与 teleop 是否经它下发开合命令是两件事 ——
        # `machine.gripper` 只开关 teleop 那一侧。
        explicit_gripper_can = (e.get("GRIPPER_CAN") or "").strip()
        gripper_can = explicit_gripper_can or ("can0" if teleop_gripper else "")
        zenoh_listen = _endpoints(
            e, "ZENOH_LISTEN_ENDPOINTS", ("tcp/0.0.0.0:7447",)
        )

        cfg = cls(
            bridge_host=host,
            bridge_port=port,
            teleop_host=teleop_host,
            teleop_port=teleop_port,
            follow_host=follow_host,
            follow_port=follow_port,
            frame_warn_ms=_float(e, "FRAME_WARN_MS", 200.0),
            frame_fallback_ms=_float(e, "FRAME_FALLBACK_MS", 500.0),
            status_hz=_float(e, "STATUS_HZ", 10.0),
            ping_hz=_float(e, "PING_HZ", 4.0),
            event_ttl_ms=_float(e, "EVENT_TTL_MS", 20_000.0),
            forward_timeout_ms=_float(e, "FORWARD_TIMEOUT_MS", 500.0),
            fallback_enabled=_bool(e, "FALLBACK_ENABLED", True),
            arm_source=_str(e, "ARM_SOURCE", "follow_server"),
            teleop_real=bool(_arm_host(e, follow_endpoint)),
            # 侧装 = 单臂且不是正装。不能只读 `TELEOP_SIDE`：`TELEOP_UPRIGHT=1`
            # 也是"切成正装"的写法，判据必须与 `_mount_kind()` 一致，否则页面上
            # 显示"水平侧装"、实际命令行却是 `--upright`（改回侧装还会被当成没改动）。
            teleop_side=(_bool(e, "TELEOP_SIDE", True) if dual else not single_upright),
            teleop_mount=teleop_mount,
            teleop_viewer=_viewer(e),
            teleop_hand=_bool(e, "TELEOP_HAND", False),
            teleop_gripper=teleop_gripper,
            follow_mode=_follow_mode(e),
            follow_ctrl_mode=_str(
                e, "FOLLOW_SERVER_CTRL_MODE", DEFAULT_FOLLOW_CTRL_MODE
            ),
            follow_serial=_str(e, "FOLLOW_SERVER_SERIAL", "/dev/ttyACM0"),
            follow_can=_str(e, "FOLLOW_SERVER_CAN", "can0"),
            gripper_can=gripper_can,
            gripper_endpoint=(
                _str(e, "TELEOP_GRIPPER_REMOTE", f"{follow_host}:9003")
                if gripper_can else ""
            ),
            arm_side="" if dual else ("right" if single_upright else "left"),
            aggregator_publish_hz=_float(e, "AGGREGATOR_PUBLISH_HZ", 0.0),
            aggregator_zenoh_endpoint=_client_endpoint(zenoh_listen),
            log_level=_str(e, "LOG_LEVEL", "INFO"),
            log_format=_str(e, "LOG_FORMAT", "text"),
            log_file=_opt_path(e.get("LOG_FILE")),
            process_log_dir=Path(_str(e, "PROCESS_LOG_DIR", "logs")),
            record_telemetry=(
                _bool(e, "BRIDGE_RECORD", False)
                or _bool(e, "TELEMETRY_RECORD", False)
            ),
            record_dir=_opt_expanded_path(
                e.get("BRIDGE_RECORD_DIR") or e.get("TELEMETRY_RECORD_DIR")
            ),
            teleop_telemetry_tcp=_str(
                e, "TELEOP_TELEMETRY_TCP", DEFAULT_TELEOP_TELEMETRY_TCP
            ),
            follow_telemetry_tcp=_str(
                e, "FOLLOW_TELEMETRY_TCP", DEFAULT_FOLLOW_TELEMETRY_TCP
            ),
            teleop_telemetry_tcp_explicit=bool(
                (e.get("TELEOP_TELEMETRY_TCP") or "").strip()
            ),
            follow_telemetry_tcp_explicit=bool(
                (e.get("FOLLOW_TELEMETRY_TCP") or "").strip()
            ),
            recorder_cmd=(
                tuple(cmd)
                if (cmd := _split_cmd(e.get("TELEMETRY_RECORDER_CMD")))
                else None
            ),
            stop_processes_on_exit=_bool(e, "STOP_PROCESSES_ON_EXIT", True),
            zenoh_arm_id=_str(e, "ZENOH_ARM_ID", DEFAULT_ARM_ID),
            zenoh_mode=_zenoh_mode(e),
            zenoh_listen_endpoints=zenoh_listen,
            zenoh_connect_endpoints=_endpoints(e, "ZENOH_CONNECT_ENDPOINTS", ()),
            zenoh_reply_timeout_s=_float(e, "ZENOH_REPLY_TIMEOUT_S", 20.0),
            repo_root=_bridge_root(e),
            teleop_repo=str(_repo_dir(e, "TELEOP_REPO", TELEOP_DIR) or ""),
            follow_repo=str(_repo_dir(e, "FOLLOW_REPO", FOLLOW_DIR) or ""),
            legacy_env=legacy,
            overrides=overrides,
            overrides_path=overrides_path,
            manifest_path=_manifest_path(raw_env, explicit, manifest_path),
            base_env=raw_env,
        )
        return cfg.with_overrides(processes=_build_processes(e, cfg))


def _manifest_path(
    env: dict[str, str], explicit_env: bool, given: Path | None
) -> Path | None:
    if given is not None:
        return given
    raw = (env.get("BRIDGE_MANIFEST_FILE") or "").strip()
    if raw:
        return Path(os.path.expanduser(raw))
    # 显式传 env（用例 / --print-config）不碰用户家目录
    return None if explicit_env else settings.default_manifest_path(env)


def _mount_kind(env: dict[str, str]) -> tuple[bool, bool]:
    """`(dual, single_upright)` —— 构型判据只在 `_launcher_argv` 与 `from_env` 一处。"""
    dual = _bool(env, "TELEOP_DUAL", False)
    upright = _bool(env, "TELEOP_UPRIGHT", False)
    single_upright = not dual and (upright or not _bool(env, "TELEOP_SIDE", True))
    return dual, single_upright


def _client_endpoint(listen_endpoints: tuple[str, ...]) -> str:
    """汇总服务该连的端点：桥的监听端点，换成回环地址。

    `tcp/0.0.0.0:7447` 是监听地址，不能拿来 connect；同机汇总服务连
    `tcp/127.0.0.1:7447`。**保留监听端点的协议**（`udp/`、`tls/` 等）：写成
    `tcp/...` 会让汇总服务连一个没人听的口。桥没监听任何可用端口时按默认端口
    给一个 —— 用户可以用 `ZENOH_CONNECT_ENDPOINTS` 或 `STATUS_AGGREGATOR_CMD`
    自己指路。
    """
    hostport_schemes = ("tcp", "udp", "tls", "quic", "ws", "wss")
    for endpoint in listen_endpoints:
        raw = endpoint.strip()
        if not raw:
            continue
        scheme, sep, hostport = raw.partition("/")
        if not sep:
            scheme, hostport = "tcp", raw
        if scheme not in hostport_schemes:
            # 不是 host:port 形式的监听（如 unixsock-stream）：换不出可连的地址，
            # 看下一个；别硬拼一个 tcp 端点出来。
            continue
        host, _, port = hostport.rpartition(":")
        if not host:
            host, port = hostport, "7447"
        if host in ("0.0.0.0", "::", "[::]", "*"):
            host = "127.0.0.1"
        return f"{scheme}/{host}:{port}"
    return "tcp/127.0.0.1:7447"



def _absorb_legacy_env(env: dict[str, str]) -> tuple[dict[str, str], tuple[str, ...]]:
    """把遗留的 `METAVR_*` 折成 `TELEOP_*`。

    返回 `(折好的 env, 用到的旧名字)`。新名字优先；两个都在时不算"用了旧的"
    —— 那是迁移途中的正常状态，不该一直告警。

    为什么非认不可：见 `LEGACY_ENV_PREFIX` 那段 —— 有两个键的**缺席**会改变行为，
    而且都是往危险的方向（把不托管的进程拉起来、把仿真变成接真机）。
    """
    out = dict(env)
    used: list[str] = []
    for key in env:
        if not key.startswith(LEGACY_ENV_PREFIX):
            continue
        new = _LEGACY_ALIASES.get(key) or ("TELEOP_" + key[len(LEGACY_ENV_PREFIX):])
        if new in env:
            continue
        out[new] = env[key]
        used.append(key)
    return out, tuple(sorted(used))


def _build_processes(env: dict[str, str], cfg: Config) -> dict[str, ProcessSpec]:
    """从环境变量构造受管进程。

    默认命令 = **上游自己的启动脚本**，位置由仓库布局（submodule）推出；
    `TELEOP_CMD` / `FOLLOW_SERVER_CMD` 给完整命令行可以整个换掉。
    显式留空（变量在、内容为空）= 这个进程桥不托管；推导不出布局（没 init
    submodule、也不是从源码跑的）同样不托管，bridge.py 会把原因写进日志。

    上游仓库根可以显式指路（`TELEOP_REPO` / `FOLLOW_REPO`），不然按桥自己的
    submodule 布局推 —— 现场把上游放在别处时才需要前者。
    """
    specs: dict[str, ProcessSpec] = {}
    teleop = _teleop_spec(env, cfg, _repo_dir(env, "TELEOP_REPO", TELEOP_DIR))
    if teleop is not None:
        specs["teleop"] = teleop
    follow_dir = _repo_dir(env, "FOLLOW_REPO", FOLLOW_DIR)
    follow = _follow_spec(env, cfg, follow_dir)
    if follow is not None:
        specs["follow_server"] = follow
    # 状态汇总跟着 follow 一起托管：它是 `vr_arm` / `vr_grip` 的唯一来源，而这两条
    # 正是上位机负载 / 温度 / 夹爪面板的数据。**它不驱硬件**（只读轮询），所以默认
    # 托管是安全的；`STATUS_AGGREGATOR_CMD=` 显式留空 = 不要它。
    aggregator = _aggregator_spec(env, cfg, follow_dir)
    if aggregator is not None:
        specs["status_aggregator"] = aggregator
    return specs


def _bridge_root(env: dict[str, str]) -> Path | None:
    """桥仓库根：BRIDGE_ROOT 可以显式指路；没设就按 `__file__` 推。"""
    explicit = (env.get("BRIDGE_ROOT") or "").strip()
    if explicit:
        return Path(os.path.expanduser(explicit))
    return repo_root()


def _repo_dir(env: dict[str, str], key: str, default_rel: str) -> Path | None:
    """上游仓库根目录。

    `<KEY>`（`TELEOP_REPO` / `FOLLOW_REPO`）显式给了就用它 —— 现场把上游放在
    submodule 之外时才需要。没给就按桥的 submodule 布局推；推不出来（没 init
    submodule、也不是从源码树里跑的）返回 None，表示这个进程桥不托管。

    ⚠ 别把"指路的**空值**"当成"推导不出来"：显式留空走的是 `*_CMD` 那条路
    （见 `_build_processes` 的注释），语义是"这个进程我不要"。
    """
    explicit = (env.get(key) or "").strip()
    if explicit:
        return Path(os.path.expanduser(explicit.rstrip("/")))
    root = _bridge_root(env)
    return (root / default_rel) if root is not None else None


def _teleop_spec(
    env: dict[str, str], cfg: Config, teleop_dir: Path | None
) -> ProcessSpec | None:
    custom = _split_cmd(env.get("TELEOP_CMD"))
    if custom:
        return ProcessSpec(
            name="teleop", argv=tuple(custom), cwd=_str(env, "TELEOP_CWD", "") or None
        )
    if env.get("TELEOP_CMD") is not None or teleop_dir is None:
        return None
    return ProcessSpec(
        name="teleop",
        argv=tuple(_launcher_argv(env, cfg, teleop_dir)),
        cwd=_str(env, "TELEOP_CWD", "") or None,
        env=_child_env(env),
        kind=KIND_TELEOP,
        probe_script=str(teleop_dir / TELEOP_SCRIPT),
    )


def _launcher_argv(env: dict[str, str], cfg: Config, teleop_dir: Path) -> list[str]:
    """跑上游 launcher（`teleop/launch/run_teleop_webxr.py`）的命令行。

    上游 2026-10-15 起**参数取代了环境变量**（`--help` 即总表）：默认值写在
    `teleop/config/teleop.yaml`，命令行显式给的最优先。所以桥这边只拼命令行 ——
    找 metavr-arm 解释器、source ROS2、起 rviz、清残留进程、查端口仍归 launcher，
    那套环境知识在上游只有一份，桥复制一份就是"手工能起、服务起不来"的来源。

    launcher 只用标准库，随便哪个 python3 都能跑；要指定 metavr-arm 那个解释器
    用 `TELEOP_SERVER_PY`（转成 `--metavr-py`）或直接写进 teleop.yaml。
    """
    argv = [
        _str(env, "TELEOP_LAUNCH_PY", "python3"),
        str(teleop_dir / TELEOP_LAUNCHER),
        "--host", _str(env, "TELEOP_BIND_HOST", "127.0.0.1"),
        "--port", str(cfg.teleop_port),
    ]
    server_py = (env.get("TELEOP_SERVER_PY") or "").strip()
    if server_py:
        argv += ["--metavr-py", server_py]

    # 构型：默认单臂水平侧装（左臂，左手柄驱动）；
    # 设 TELEOP_UPRIGHT=1 或 TELEOP_SIDE=0 切到单臂正装（右臂，右手柄驱动）；
    # 设 TELEOP_DUAL=1 切到双臂（配 TELEOP_UPRIGHT=1 或 TELEOP_DUAL_UPRIGHT=1 为双臂正装）。
    dual, single_upright = _mount_kind(env)
    if dual:
        argv.append("--dual")
        if _bool(env, "TELEOP_UPRIGHT", False) or _bool(env, "TELEOP_DUAL_UPRIGHT", False):
            argv.append("--upright")
    elif single_upright:
        argv.append("--upright")
    else:
        argv.append("--side")

    argv += ["--viewer", _viewer(env)]

    ik = (env.get("TELEOP_IK") or "").strip()
    if ik:
        argv += ["--ik", ik]

    # 真机桥接：显式留空 TELEOP_ARM_HOST = 只跑仿真；未设置 = 默认接本服务的 follow_server
    arm_host = _arm_host(env, cfg.follow_endpoint)
    real_left = (env.get("TELEOP_REAL_LEFT") or "").strip()
    if arm_host:
        if not dual and not single_upright:
            # 单臂侧装占 left 槽（左手柄驱动），真机挂在 --real-left 上
            argv += ["--real", "--real-left", real_left or arm_host]
            real_left = ""
        else:
            # 单臂正装 / 双臂右臂占 right 槽，真机挂在 --real-right 上
            argv += ["--real", "--real-right", arm_host]
    if real_left:
        argv += ["--real-left", real_left]

    # 末端执行器：驱动都在 follow 仓（hand_server.py / 夹爪服务），teleop 只经 TCP 发指令，
    # 默认落在 follow 那台机器上。上游从 CAN 改成远端之后，这里的 `*_CAN*` 就没有意义了。
    if _bool(env, "TELEOP_HAND", False):
        argv += ["--hand", "--hand-remote",
                 _str(env, "TELEOP_HAND_REMOTE", f"{cfg.follow_host}:9004")]
    if _bool(env, "TELEOP_GRIPPER", False):
        argv += ["--gripper", "--gripper-remote",
                 _str(env, "TELEOP_GRIPPER_REMOTE", f"{cfg.follow_host}:9003")]
    return argv


def _follow_spec(
    env: dict[str, str], cfg: Config, follow_dir: Path | None
) -> ProcessSpec | None:
    custom = _split_cmd(env.get("FOLLOW_SERVER_CMD"))
    if custom:
        return ProcessSpec(
            name="follow_server",
            argv=tuple(custom),
            cwd=_str(env, "FOLLOW_SERVER_CWD", "") or None,
        )
    if env.get("FOLLOW_SERVER_CMD") is not None or follow_dir is None:
        return None

    mode = _follow_mode(env)
    # 参数原样透传给上游脚本（它 exec 到真正的 server），所以硬件检查还能从 argv
    # 里拿到串口 / CAN 口；litearm SDK 的 PYTHONPATH 由上游脚本自己拼。
    argv = [
        "bash", str(follow_dir / FOLLOW_LAUNCHERS[mode]),
        "--host", _str(env, "FOLLOW_SERVER_BIND_HOST", "127.0.0.1"),
        "--tcp-port", str(cfg.follow_port),
    ]
    if mode == "stm32":
        argv += ["--mode", _str(env, "FOLLOW_SERVER_CTRL_MODE", DEFAULT_FOLLOW_CTRL_MODE),
                 "--port", _str(env, "FOLLOW_SERVER_SERIAL", "/dev/ttyACM0")]
        no_slew = _opt_bool(env, "FOLLOW_SERVER_NO_SLEW_LIMIT")
        if no_slew is True:
            argv.append("--no-slew-limit")
        elif no_slew is False:
            argv.append("--slew-limit")
    else:
        argv += ["--iface", _str(env, "FOLLOW_SERVER_CAN", "can0")]
        if _bool(env, "FOLLOW_SERVER_DRY_RUN", False):
            argv.append("--dry-run")
    return ProcessSpec(
        name="follow_server",
        argv=tuple(argv),
        cwd=_str(env, "FOLLOW_SERVER_CWD", "") or None,
        kind=KIND_FOLLOW_STM32 if mode == "stm32" else KIND_FOLLOW_SDK,
        probe_script=str(follow_dir / FOLLOW_SCRIPTS[mode]),
    )


def _aggregator_spec(
    env: dict[str, str], cfg: Config, follow_dir: Path | None
) -> ProcessSpec | None:
    """状态汇总服务：把各 follow 服务的状态只读轮询下来，按臂发 `vr_arm` / `vr_grip`。

    连的是**桥的 zenoh 监听端点**（client 模式，不另开 17449 端口）：这样上位机从桥
    那一条会话就能同时订到 `vr_status` 与设备状态，不需要再知道第二个端点。

    `--arm` / `--gripper` 的默认值来自环境变量；臂映射记录（`arms.set`）会在进程
    启动前把它们换成操作员确认过的口（见 `manifest.Manifest.apply_to_processes`）。
    `AGGREGATOR_PUBLISH_HZ` 显式给了才传 `--publish-hz`，否则用 follow.yaml 的
    `aggregator.publish_hz`。

    自定义命令（`STATUS_AGGREGATOR_CMD`）原样用；显式留空 = 这个进程桥不托管。
    """
    custom = _split_cmd(env.get("STATUS_AGGREGATOR_CMD"))
    if custom:
        return ProcessSpec(name="status_aggregator", argv=tuple(custom))
    if env.get("STATUS_AGGREGATOR_CMD") is not None or follow_dir is None:
        return None
    launcher = follow_dir / DEFAULT_AGGREGATOR_LAUNCHER
    if not launcher.exists():
        return None

    device = cfg.follow_serial if cfg.follow_mode == "stm32" else cfg.follow_can
    arm_spec = (
        f"{cfg.zenoh_arm_id}={device}@{cfg.follow_endpoint}"
        if device else f"{cfg.zenoh_arm_id}={cfg.follow_endpoint}"
    )
    gripper_spec = (
        f"{cfg.zenoh_arm_id}={cfg.gripper_can}@{cfg.gripper_endpoint}"
        if cfg.gripper_can and cfg.gripper_endpoint else "none"
    )
    argv = [
        "bash", str(launcher),
        "--prefix", PREFIX,
        "--zenoh-mode", "client",
        "--zenoh-connect", cfg.aggregator_zenoh_endpoint,
        "--arm", arm_spec,
        "--gripper", gripper_spec,
    ]
    if cfg.aggregator_publish_hz > 0:
        argv += ["--publish-hz", f"{cfg.aggregator_publish_hz:g}"]
    return ProcessSpec(
        name="status_aggregator",
        argv=tuple(argv),
        kind=KIND_AGGREGATOR,
        probe_script=str(follow_dir / DEFAULT_AGGREGATOR_SCRIPT),
    )


def _child_env(env: dict[str, str]) -> dict[str, str]:
    """透传给受管进程的额外环境变量（PYTHONPATH 之类）。

    上游自己拼环境（conda / ROS2 / litearm SDK），所以这里默认什么都不加；
    留着是为了 `TELEOP_PYTHONPATH` 这类逃生口，以及少见的就地调试。
    """
    parts: list[str] = []
    for key in ("PYTHONPATH", "TELEOP_PYTHONPATH"):
        value = (env.get(key) or "").strip()
        if value:
            parts.append(value)
    out: dict[str, str] = {}
    if parts:
        out["PYTHONPATH"] = os.pathsep.join(parts)
    return out


def _follow_mode(env: dict[str, str]) -> str:
    mode = _str(env, "FOLLOW_SERVER_MODE", "stm32").strip().lower()
    return mode if mode in FOLLOW_LAUNCHERS else "stm32"


def _arm_host(env: dict[str, str], follow_endpoint: str) -> str:
    """真机 follow_server 的地址。空串 = 只跑仿真。

    三种写法，优先级从高到低：

    * `TELEOP_REAL=1/0` —— 配置面板写的就是它（`machine.real`）。`1` 接到本服务的
      follow_server，`0` 只跑仿真；
    * `TELEOP_ARM_HOST=<host:port>` —— 老写法；显式留空（`TELEOP_ARM_HOST=`）
      表示只跑仿真（这是**缺席会变危险**的那类键，见 LEGACY_ENV_PREFIX）；
    * 都没写 = 默认接本服务的 follow_server。
    """
    if "TELEOP_REAL" in env:
        return follow_endpoint if _bool(env, "TELEOP_REAL", True) else ""
    if "TELEOP_ARM_HOST" in env:
        return (env.get("TELEOP_ARM_HOST") or "").strip()
    return follow_endpoint


def _viewer(env: dict[str, str]) -> str:
    viewer = _str(env, "TELEOP_VIEWER", "gui")
    return viewer if viewer in ("gui", "rviz") else "gui"


#: `teleop.start` 按次覆盖 `--viewer` 的允许值。`none` = 无窗口（pybullet DIRECT，
#: 也不起 RViz2）—— 调用方自己已有视图时才用（Studio 的 3D 预览就是）。部署配置
#: `TELEOP_VIEWER` 仍只认 gui/rviz：无头是**这次会话**的选择，不是这台机器的事实。
VIEWERS = ("gui", "rviz", "none")


def replace_viewer(argv: tuple[str, ...], viewer: str) -> tuple[str, ...]:
    """返回把 `--viewer` 的值换掉的 argv；没有这个参数就原样返回。

    只换值、不追加：自定义 `TELEOP_CMD` 认不认 `--viewer` 是操作员的事，替它加一个
    不认识的参数只会把"进程起不来"变成更难查的错。
    """
    args = list(argv)
    for index, token in enumerate(args):
        if token == "--viewer" and index + 1 < len(args):
            args[index + 1] = viewer
            break
        if token.startswith("--viewer="):
            args[index] = f"--viewer={viewer}"
            break
    return tuple(args)


def option_value(argv: tuple[str, ...], flag: str) -> str | None:
    """读取 argv 中 `--flag 值` 或 `--flag=值` 的最后一个有效取值；不存在返回 None。"""
    found: str | None = None
    for index, token in enumerate(argv):
        if token == flag and index + 1 < len(argv):
            candidate = argv[index + 1]
            if not candidate.startswith("--"):
                found = candidate
        elif token.startswith(flag + "="):
            found = token.split("=", 1)[1]
    return found


def with_teleop_telemetry(
    spec: ProcessSpec, endpoint: str
) -> tuple[tuple[str, ...], dict[str, str], str]:
    """为单次录制会话注入 teleop 侧本地 TCP 遥测参数（不修改配置原件）。

    返回 `(argv, env_overrides, effective_endpoint)`：
    * 若命令行已显式带 `--joint-tcp`，直接沿用该地址；
    * 标准托管 teleop（`KIND_TELEOP`）追加 `--joint-telemetry --joint-tcp <endpoint>`
      （并移除可能存在的 `--no-joint-telemetry`），覆盖 yaml 而不必手改配置文件；
    * 自定义命令（`KIND_CUSTOM`）不擅自追加未知 flag，仅通过环境变量告知端点。
    """
    existing = option_value(spec.argv, "--joint-tcp")
    if existing:
        return spec.argv, {}, existing
    if spec.kind == KIND_TELEOP:
        args = [tok for tok in spec.argv if tok != "--no-joint-telemetry"]
        if "--joint-telemetry" not in args:
            args.append("--joint-telemetry")
        args += ["--joint-tcp", endpoint]
        return tuple(args), {}, endpoint
    return spec.argv, {"LITEARM_TELEMETRY_TCP": endpoint}, endpoint


def with_follow_telemetry(
    spec: ProcessSpec,
    endpoint: str,
    *,
    arm_side: str = "",
    arm_id: str = "",
) -> tuple[tuple[str, ...], dict[str, str], str]:
    """为单次录制会话注入 follow_server 侧本地 TCP 遥测参数（不修改配置原件）。"""
    existing = option_value(spec.argv, "--telemetry-tcp")
    if existing:
        return spec.argv, {}, existing
    if spec.kind in (KIND_FOLLOW_STM32, KIND_FOLLOW_SDK):
        args = [tok for tok in spec.argv if tok != "--no-telemetry"]
        args += ["--telemetry-tcp", endpoint]
        if arm_side in ("left", "right") and option_value(spec.argv, "--arm") is None:
            args += ["--arm", arm_side]
        if arm_id and option_value(spec.argv, "--arm-id") is None:
            args += ["--arm-id", arm_id]
        return tuple(args), {}, endpoint
    return spec.argv, {"LITEARM_TELEMETRY_TCP": endpoint}, endpoint


def build_recorder_spec(
    cfg: Config,
    out_path: Path,
    endpoints: tuple[str, ...],
) -> ProcessSpec | None:
    """构造单次 VR 会话的关节遥测录制受管进程。"""
    if cfg.recorder_cmd:
        args = list(cfg.recorder_cmd)
        if option_value(tuple(args), "--out") is None:
            args += ["--out", str(out_path)]
        if option_value(tuple(args), "--tcp") is None:
            for ep in endpoints:
                args += ["--tcp", ep]
        return ProcessSpec(
            name=RECORDER_PROCESS,
            argv=tuple(args),
            env={
                "LITEARM_RECORD_OUT": str(out_path),
                "LITEARM_RECORD_ENDPOINTS": ",".join(endpoints),
            },
            kind=KIND_CUSTOM,
        )

    teleop_repo = (
        Path(cfg.teleop_repo)
        if cfg.teleop_repo
        else ((cfg.repo_root / TELEOP_DIR) if cfg.repo_root is not None else None)
    )
    if teleop_repo is None:
        return None
    script = teleop_repo / TELEOP_RECORDER_SCRIPT
    argv = [
        sys.executable,
        str(script),
        "record",
        "--no-zenoh",
        "--out",
        str(out_path),
    ]
    for ep in endpoints:
        argv += ["--tcp", ep]
    return ProcessSpec(
        name=RECORDER_PROCESS,
        argv=tuple(argv),
        env=_child_env(cfg.base_env or {}),
        kind=KIND_RECORDER,
        probe_script=str(script),
    )


def _split_cmd(value: str | None) -> list[str] | None:
    if value is None:
        return None
    text = value.strip()
    if not text:
        return None
    try:
        return shlex.split(text)
    except ValueError:
        return None


_ZENOH_MODES = ("peer", "client", "router")


def _zenoh_mode(env: dict[str, str]) -> str:
    """zenoh 会话模式。认不出来就用 peer —— 那是本服务唯一说得通的一种：

    peer 既连出去又让人连进来（teleop 与同机的 ctl 都靠它）；client 只能连出去，
    会把"等对端连进来"这条路掐掉。
    """
    mode = _str(env, "ZENOH_MODE", "peer").strip().lower()
    return mode if mode in _ZENOH_MODES else "peer"


def _endpoints(env: dict[str, str], key: str, default: tuple[str, ...]) -> tuple[str, ...]:
    """逗号分隔的端点表。

    **显式留空（变量在、内容为空）= 空表**，不是"用默认值" —— 与 `*_CMD` 那套语义
    一致：留空是一个决定，不是没配置。所以要"不听任何端口"就写 `X=`。
    """
    if key not in env:
        return default
    raw = (env.get(key) or "").strip()
    if not raw:
        return ()
    return tuple(part.strip() for part in raw.split(",") if part.strip())


def _str(env: dict[str, str], key: str, default: str) -> str:
    value = env.get(key)
    if value is None:
        return default
    value = value.strip()
    return value if value else default


def _int(env: dict[str, str], key: str, default: int) -> int:
    raw = (env.get(key) or "").strip()
    if not raw:
        return default
    try:
        return int(raw)
    except ValueError:
        return default


def _float(env: dict[str, str], key: str, default: float) -> float:
    raw = (env.get(key) or "").strip()
    if not raw:
        return default
    try:
        return float(raw)
    except ValueError:
        return default


def _bool(env: dict[str, str], key: str, default: bool) -> bool:
    raw = (env.get(key) or "").strip().lower()
    if not raw:
        return default
    if raw in ("1", "true", "yes", "y", "on"):
        return True
    if raw in ("0", "false", "no", "n", "off"):
        return False
    return default


def _opt_bool(env: dict[str, str], key: str) -> bool | None:
    raw = (env.get(key) or "").strip().lower()
    if not raw:
        return None
    if raw in ("1", "true", "yes", "y", "on"):
        return True
    if raw in ("0", "false", "no", "n", "off"):
        return False
    return None


def _opt_path(value: str | None) -> Path | None:
    text = (value or "").strip()
    return Path(text) if text else None


def _opt_expanded_path(value: str | None) -> Path | None:
    text = (value or "").strip()
    return Path(os.path.expanduser(text)) if text else None
