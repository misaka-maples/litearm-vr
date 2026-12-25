"""桥的配置面：`config.schema` / `config.set` / `config.reset` 的同一份定义。

桥本身是**环境变量启动**的（DESIGN §7，systemd 的 EnvironmentFile）。这一层在上面
加一层**覆盖层**（`overrides.json`）：

    覆盖层（上位机页面改的） > 环境变量（装机时写的） > 出厂默认

两条纪律：

* **哪些键能改、各自什么取值、改完怎么生效，只在 `SETTINGS` 这一张表里定义。**
  上位机页面不写死任何键名（它按 `kind` 选控件、按 `apply` 显示"要重启"），所以桥
  以后加一项，页面不用改一行。
* **不认识的键一律拒绝，并点名。** 静默回落到默认值会让"改了却没变"成为现场最难
  查的一类问题。

生效档位（`apply`）：

| 档位 | 含义 | 今天有哪些 |
| --- | --- | --- |
| `live` | 当场生效 | `bridge.log_level`、`effector.gripper_tcp_offset`、`teleop.q_home`、`teleop.single_q_home` |
| `restart` | 写进覆盖层，**重启桥**后生效；保存回执里会标明 `pending_restart` | 其余可写项 |
| `locked` | 不从页面上改（改了会把上位机自己踢下线，或属于部署事实） | `bridge.host/port/...` |

为什么没有 `respec`（重建受管进程命令行、不重启桥）：受管进程的命令行是启动那一刻
冻下来的，改它要同时处理"正在跟随不能改"与"空闲时改完下一拍生效"两件事。今天没有
这个必要 —— 配置面板的门禁本来就是"没在遥操才能改"，而重启桥本来就会重启受管进程。
表里留 `apply` 这个字段，将来真要做 respec 时只动这一处。
"""

from __future__ import annotations

import json
import logging
import math
import os
import tempfile
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Iterable, Mapping, Sequence

__all__ = [
    "APPLY_LIVE",
    "APPLY_RESTART",
    "APPLY_LOCKED",
    "MISSING",
    "Setting",
    "SettingsError",
    "SETTINGS",
    "BY_PATH",
    "MOUNT_ENV",
    "coerce",
    "parse_home_pose",
    "parse_tcp_offset",
    "config_home",
    "default_overrides_path",
    "default_manifest_path",
    "load_overrides",
    "save_overrides",
    "apply_overrides_to_env",
    "entries",
    "schema",
]

log = logging.getLogger("litearm_vr_bridge.settings")

APPLY_LIVE = "live"
APPLY_RESTART = "restart"
APPLY_LOCKED = "locked"

MISSING = object()


class SettingsError(ValueError):
    """配置项不合规（取值不认、类型不对、键不存在）。消息直接给操作员看。"""


@dataclass(frozen=True)
class Setting:
    """一项可描述的配置。

    `attr` 是它在 `Config` 上的读口（`config.schema` 的 `value` 从这里来）；
    `env` 是它背后的环境变量名（`source: "config"` 与写回覆盖层都靠它）。
    一个键只对应**一个**主环境变量；别的同义变量只用于判断"部署时配过"。
    """

    path: str
    kind: str                     # bool | enum | int | text
    attr: str
    env: tuple[str, ...]
    apply: str
    values: tuple[str, ...] = ()
    minimum: float | None = None
    maximum: float | None = None
    doc: str = ""
    writable: bool = True
    locked_why: str | None = None
    #: 兼容旧键：仍从覆盖层 / 环境读取，但不进 `config.schema`（页面上不再出现）。
    hidden: bool = False

    @property
    def section(self) -> str:
        return self.path.split(".", 1)[0]

    @property
    def key(self) -> str:
        return self.path.split(".", 1)[1]

    @property
    def primary_env(self) -> str | None:
        return self.env[0] if self.env else None


# ── 配置总表 ────────────────────────────────────────────────────────────────
#
# 顺序就是 `config.schema` 返回的顺序（页面按 section 分组，段内保持这个顺序）。
# `doc` 是给操作员看的原话，页面上原样显示，不进 i18n。
SETTINGS: tuple[Setting, ...] = (
    # ── 这台机器是什么 ──────────────────────────────────────────────────────
    Setting(
        "machine.real", "bool", "teleop_real", ("TELEOP_REAL", "TELEOP_ARM_HOST"),
        APPLY_RESTART,
        doc="true = 接真机（teleop 带 --real）；false = 只跑仿真，不碰机械臂",
    ),
    Setting(
        "machine.side", "bool", "teleop_side", ("TELEOP_SIDE", "TELEOP_UPRIGHT"),
        APPLY_RESTART, hidden=True,
        doc="已弃用的兼容键（旧覆盖层仍生效）：单臂安装方向；新页面改用 machine.mount",
    ),
    Setting(
        "machine.mount", "enum", "teleop_mount",
        ("TELEOP_DUAL", "TELEOP_SIDE", "TELEOP_UPRIGHT", "TELEOP_DUAL_UPRIGHT"),
        APPLY_RESTART,
        values=("single_side", "single_upright", "dual_side", "dual_upright"),
        doc="整机构型：单/双臂 × 侧装/正装；保存后需重启桥",
    ),
    Setting(
        "machine.viewer", "enum", "teleop_viewer", ("TELEOP_VIEWER",),
        APPLY_RESTART, values=("gui", "rviz"),
        doc="teleop 的显示窗口；rviz 需要 ROS2",
    ),
    Setting(
        "machine.hand", "bool", "teleop_hand", ("TELEOP_HAND",),
        APPLY_RESTART,
        doc="灵巧手开关（经远端 hand_server）",
    ),
    Setting(
        "machine.gripper", "bool", "teleop_gripper", ("TELEOP_GRIPPER",),
        APPLY_RESTART,
        doc="夹爪开关（本机端点由桥托管 gripper_server，远端端点外部运行；CAN 口在臂映射卡里改）",
    ),
    Setting(
        "effector.gripper_tcp_offset", "text", "gripper_tcp_offset",
        ("TELEOP_GRIPPER_TCP_OFFSET",),
        APPLY_LIVE,
        doc="夹爪法兰系 TCP 偏置 [x, y, z]（米，JSON 数组或逗号/空格分隔，如 [0, 0, 0.1627]）；"
            "留空 = 回退 TELEOP_TCP_OFFSET / teleop.yaml；松开 grip 时保存立即生效",
    ),
    Setting(
        "teleop.q_home", "text", "teleop_q_home", ("TELEOP_Q_HOME",),
        APPLY_LIVE,
        doc="侧装七关节 A 键回零 home 位姿（single_side / dual_side，弧度，JSON 数组或逗号/空格分隔）；"
            "留空 = 用 teleop.yaml 的 q_home；保存立即生效，无需重启桥",
    ),
    Setting(
        "teleop.single_q_home", "text", "teleop_single_q_home", ("TELEOP_SINGLE_Q_HOME",),
        APPLY_LIVE,
        doc="正装七关节 A 键回零 home 位姿（single_upright / dual_upright，弧度，JSON 数组或逗号/空格分隔）；"
            "留空 = 用 teleop.yaml 的 single_q_home；保存立即生效，无需重启桥",
    ),
    # ── 跟随服务怎么跑 ──────────────────────────────────────────────────────
    Setting(
        "follow.mode", "enum", "follow_mode", ("FOLLOW_SERVER_MODE",),
        APPLY_RESTART, values=("stm32", "sdk"),
        doc="stm32 = 串口 + 固件控制律；sdk = CAN + 主机控制律",
    ),
    Setting(
        "follow.ctrl_mode", "text", "follow_ctrl_mode", ("FOLLOW_SERVER_CTRL_MODE",),
        APPLY_RESTART,
        doc="上游 --mode：jf | js | j | mit；jf 需要板上固件 ≥ 1.9.0",
    ),
    Setting(
        "follow.serial", "text", "follow_serial", ("FOLLOW_SERVER_SERIAL",),
        APPLY_RESTART,
        doc="STM32 串口；留空 = 上游自动发现。臂映射卡确认过的口**优先于**这里",
    ),
    Setting(
        "follow.can", "text", "follow_can", ("FOLLOW_SERVER_CAN",),
        APPLY_RESTART,
        doc="sdk 模式的 CAN 接口（can0）",
    ),
    # ── 桥自己 ──────────────────────────────────────────────────────────────
    Setting(
        "bridge.log_level", "enum", "log_level", ("LOG_LEVEL",),
        APPLY_LIVE, values=("DEBUG", "INFO", "WARNING", "ERROR"),
        doc="修改后立即生效",
    ),
    Setting(
        "bridge.status_hz", "int", "status_hz", ("STATUS_HZ",),
        APPLY_RESTART, minimum=1, maximum=60,
        doc="状态快照推送频率（Hz）；3D 预览想更平滑可提到 20~30",
    ),
    # 改了会把上位机自己踢下线：话题换一段、端点换一个，连回执都送不回来。
    Setting(
        "bridge.host", "text", "bridge_host", ("BRIDGE_HOST",),
        APPLY_LOCKED, writable=False,
        locked_why="改了头显就连不上这台桥；现场只能改 EnvironmentFile 再重启服务。",
    ),
    Setting(
        "bridge.port", "int", "bridge_port", ("BRIDGE_PORT",),
        APPLY_LOCKED, writable=False,
        locked_why="改了头显就连不上这台桥；现场只能改 EnvironmentFile 再重启服务。",
    ),
    Setting(
        "bridge.zenoh_arm_id", "text", "zenoh_arm_id", ("ZENOH_ARM_ID",),
        APPLY_LOCKED, writable=False,
        locked_why="话题中段；改了上位机就订不到快照，连回执都送不回来。",
    ),
    Setting(
        "bridge.zenoh_listen", "text", "zenoh_listen", ("ZENOH_LISTEN_ENDPOINTS",),
        APPLY_LOCKED, writable=False,
        locked_why="改了会把上位机自己踢下线：端点换一个，连回执都送不回来。",
    ),
    Setting(
        "bridge.zenoh_connect", "text", "zenoh_connect", ("ZENOH_CONNECT_ENDPOINTS",),
        APPLY_LOCKED, writable=False,
        locked_why="会话拓扑属于部署事实（谁连谁）；页面上改会在重启时换错对端。",
    ),
    # ── 安全阈值 ────────────────────────────────────────────────────────────
    Setting(
        "safety.fallback_enabled", "bool", "fallback_enabled", ("FALLBACK_ENABLED",),
        APPLY_RESTART,
        doc="关掉后无帧超时只记事件、不自动 hold（排障用，别在生产关）",
    ),
    Setting(
        "safety.frame_warn_ms", "int", "frame_warn_ms", ("FRAME_WARN_MS",),
        APPLY_RESTART, minimum=10,
        doc="帧流异常告警阈值（ms）",
    ),
    Setting(
        "safety.frame_fallback_ms", "int", "frame_fallback_ms", ("FRAME_FALLBACK_MS",),
        APPLY_RESTART, minimum=10,
        doc="兜底 hold 阈值（ms），不能小于告警阈值",
    ),
    # ── 上游在哪（部署事实） ────────────────────────────────────────────────
    Setting(
        "upstream.teleop_repo", "text", "teleop_repo", ("TELEOP_REPO",),
        APPLY_LOCKED, writable=False,
        locked_why="上游位置属于部署事实（包安装 / submodule 布局）；改了会拉到另一份上游。",
    ),
    Setting(
        "upstream.follow_repo", "text", "follow_repo", ("FOLLOW_REPO",),
        APPLY_LOCKED, writable=False,
        locked_why="上游位置属于部署事实（包安装 / submodule 布局）；改了会拉到另一份上游。",
    ),
)

BY_PATH: dict[str, Setting] = {spec.path: spec for spec in SETTINGS}

#: `machine.mount` 展开成四个环境变量。四个都写：旧覆盖层残留的
#: `TELEOP_UPRIGHT=1` 会在重启后把 `single_side` 静默翻成正装。
MOUNT_ENV: dict[str, dict[str, str]] = {
    "single_side": {
        "TELEOP_DUAL": "0", "TELEOP_SIDE": "1",
        "TELEOP_UPRIGHT": "0", "TELEOP_DUAL_UPRIGHT": "0",
    },
    "single_upright": {
        "TELEOP_DUAL": "0", "TELEOP_SIDE": "0",
        "TELEOP_UPRIGHT": "1", "TELEOP_DUAL_UPRIGHT": "0",
    },
    "dual_side": {
        "TELEOP_DUAL": "1", "TELEOP_SIDE": "1",
        "TELEOP_UPRIGHT": "0", "TELEOP_DUAL_UPRIGHT": "0",
    },
    "dual_upright": {
        "TELEOP_DUAL": "1", "TELEOP_SIDE": "1",
        "TELEOP_UPRIGHT": "1", "TELEOP_DUAL_UPRIGHT": "1",
    },
}


# ── 覆盖层文件 ──────────────────────────────────────────────────────────────
def config_home(env: Mapping[str, str] | None = None) -> Path:
    """`~/.config/litearm-vr-bridge`（尊重 `XDG_CONFIG_HOME`）。"""
    environment = os.environ if env is None else env
    base = (environment.get("XDG_CONFIG_HOME") or "").strip()
    root = Path(base).expanduser() if base else Path.home() / ".config"
    return root / "litearm-vr-bridge"


def default_overrides_path(env: Mapping[str, str] | None = None) -> Path:
    return config_home(env) / "overrides.json"


def default_manifest_path(env: Mapping[str, str] | None = None) -> Path:
    return config_home(env) / "arms.json"


def load_overrides(path: Path | None) -> dict[str, Any]:
    """读覆盖层；读不了 / 跑题的行**跳过并告警**，不拦桥启动。

    跳过而不是报错退出：覆盖层是上位机写的，一个坏字节不该让整条链路起不来。
    但也不能静默 —— 那会让"明明改过却没生效"变成一条查不出来的线索。
    """
    if path is None:
        return {}
    try:
        raw = path.read_text(encoding="utf-8")
    except FileNotFoundError:
        return {}
    except OSError as exc:
        log.warning("配置覆盖层读不出来（%s）：%s", path, exc)
        return {}
    try:
        data = json.loads(raw) if raw.strip() else {}
    except ValueError as exc:
        log.warning("配置覆盖层不是 JSON（%s）：%s —— 本次按空覆盖处理", path, exc)
        return {}
    if not isinstance(data, dict):
        log.warning("配置覆盖层不是一个对象（%s），本次按空覆盖处理", path)
        return {}

    out: dict[str, Any] = {}
    for key, value in data.items():
        spec = BY_PATH.get(str(key))
        if spec is None:
            log.warning("配置覆盖层里有不认识的键 %r（%s），跳过", key, path)
            continue
        if not spec.writable:
            log.warning("配置覆盖层想改只读项 %s（%s），跳过", key, path)
            continue
        try:
            out[str(key)] = coerce(spec, value)
        except SettingsError as exc:
            log.warning("配置覆盖层的 %s 不合规（%s），跳过：%s", key, path, exc)
    return out


def save_overrides(path: Path, overrides: Mapping[str, Any]) -> None:
    """原子写覆盖层（同目录临时文件 + `os.replace`）。失败抛 OSError。

    已知的键按声明类型归一化后再写（`"debug"` → `"DEBUG"`、`"0"` → `false`）：
    文件是下一位读的人（或改的人）看到的唯一正本，别让写法随调用方变。
    """
    path.parent.mkdir(parents=True, exist_ok=True)
    canonical: dict[str, Any] = {}
    for key, value in overrides.items():
        spec = BY_PATH.get(str(key))
        if spec is not None:
            try:
                canonical[str(key)] = coerce(spec, value)
                continue
            except SettingsError:
                pass
        canonical[str(key)] = value
    payload = json.dumps(canonical, ensure_ascii=False, indent=2, sort_keys=True) + "\n"
    tmp_name: str | None = None
    try:
        fd, tmp_name = tempfile.mkstemp(prefix=path.name + ".", suffix=".tmp", dir=path.parent)
        with os.fdopen(fd, "w", encoding="utf-8") as handle:
            handle.write(payload)
            handle.flush()
            os.fsync(handle.fileno())
        os.replace(tmp_name, path)
        tmp_name = None
    finally:
        if tmp_name is not None:
            try:
                os.unlink(tmp_name)
            except OSError:
                pass


# ── 取值与转换 ──────────────────────────────────────────────────────────────
_TRUE = ("1", "true", "yes", "y", "on")
_FALSE = ("0", "false", "no", "n", "off")


def _parse_float_vector(
    value: Any, *, path: str, length: int, label: str
) -> list[float]:
    if value is None:
        return []
    if isinstance(value, str):
        text = value.strip()
        if not text:
            return []
        try:
            parsed: Any = json.loads(text)
        except ValueError:
            parsed = text.replace(",", " ").split()
    elif isinstance(value, (list, tuple)):
        parsed = list(value)
    else:
        raise SettingsError(f"{path} 得是 {length} 个数字（{label}），拿到 {value!r}")
    if not isinstance(parsed, (list, tuple)):
        raise SettingsError(f"{path} 得是 {length} 个数字（{label}），拿到 {value!r}")
    numbers: list[float] = []
    for item in parsed:
        if isinstance(item, bool):
            raise SettingsError(f"{path} 得是 {length} 个数字（{label}），拿到 {value!r}")
        try:
            num = float(item)
        except (TypeError, ValueError):
            raise SettingsError(
                f"{path} 得是 {length} 个数字（{label}），拿到 {value!r}"
            ) from None
        if not math.isfinite(num):
            raise SettingsError(f"{path} 不能包含 NaN / inf")
        numbers.append(0.0 if num == 0.0 else num)
    if len(numbers) != length:
        raise SettingsError(
            f"{path} 需要 {length} 个数字（{label}），拿到 {len(numbers)} 个"
        )
    return numbers


def parse_home_pose(value: Any, *, path: str = "teleop.q_home") -> list[float]:
    """把七关节 home pose 解析成弧度列表；空串 = 未设置。"""
    return _parse_float_vector(
        value, path=path, length=7, label="关节角，弧度"
    )


def parse_tcp_offset(value: Any) -> list[float]:
    """把夹爪 TCP 偏置解析成 3 维米值列表 [x, y, z]；空串 = 未设置。"""
    return _parse_float_vector(
        value, path="effector.gripper_tcp_offset", length=3, label="x/y/z，米"
    )


def coerce(spec: Setting, value: Any) -> Any:
    """把页面交回来的值转成桥内部的值；不认就抛 `SettingsError`（带原话）。"""
    if spec.kind == "bool":
        if isinstance(value, bool):
            return value
        text = str(value).strip().lower()
        if text in _TRUE:
            return True
        if text in _FALSE:
            return False
        raise SettingsError(f"{spec.path} 得是 true / false，拿到 {value!r}")

    if spec.kind == "int":
        try:
            number = int(str(value).strip())
        except (TypeError, ValueError):
            raise SettingsError(f"{spec.path} 得是整数，拿到 {value!r}") from None
        if spec.minimum is not None and number < spec.minimum:
            raise SettingsError(f"{spec.path} 不能小于 {spec.minimum:g}，拿到 {number}")
        if spec.maximum is not None and number > spec.maximum:
            raise SettingsError(f"{spec.path} 不能大于 {spec.maximum:g}，拿到 {number}")
        return number

    if spec.kind == "enum":
        text = str(value).strip()
        for option in spec.values:
            if text.lower() == option.lower():
                return option
        raise SettingsError(
            f"{spec.path} 只认 {' / '.join(spec.values)}，拿到 {value!r}"
        )

    if spec.path in ("teleop.q_home", "teleop.single_q_home"):
        numbers = parse_home_pose(value, path=spec.path)
        return "" if not numbers else json.dumps(numbers)

    if spec.path == "effector.gripper_tcp_offset":
        numbers = parse_tcp_offset(value)
        return "" if not numbers else json.dumps(numbers)

    return str(value)


def _env_text(spec: Setting, value: Any) -> str:
    if spec.kind == "bool":
        return "1" if value else "0"
    return str(value)


def apply_overrides_to_env(
    env: Mapping[str, str], overrides: Mapping[str, Any]
) -> dict[str, str]:
    """把覆盖层折成环境变量（覆盖层压过环境变量）。

    只设**主**变量。读不了的项跳过 —— `load_overrides` 已经校验过一遍；这里再挡
    一次，是为了让手工构造的 `overrides`（测试 / 将来别的入口）也不会把桥带歪。
    """
    out = dict(env)
    for spec in SETTINGS:
        if spec.path not in overrides or not spec.writable:
            continue
        primary = spec.primary_env
        if primary is None:
            continue
        try:
            value = coerce(spec, overrides[spec.path])
        except SettingsError as exc:
            log.warning("覆盖层里的 %s 不合规，忽略：%s", spec.path, exc)
            continue
        if spec.path == "machine.mount":
            out.update(MOUNT_ENV[value])
            continue
        out[primary] = _env_text(spec, value)
        if spec.path == "machine.side":
            # `TELEOP_UPRIGHT` 是同一个意思的另一种写法，且判据里压过 TELEOP_SIDE。
            # 页面上动了 `side` 就以它为准，否则"改了却没变"。
            out["TELEOP_UPRIGHT"] = "0"
    return out


# ── 给上位机的视图 ──────────────────────────────────────────────────────────
def _source(
    spec: Setting,
    file_overrides: Mapping[str, Any],
    effective: Mapping[str, Any],
    base_env: Mapping[str, str],
) -> str:
    # 存了但还没生效（重启档）时 `effective` 可能没有它 —— 仍然要说 "override"：
    # 覆盖层里确实有这一条，页面上那行"重置"与"还没生效"要一起看才成立。
    if spec.path in file_overrides or spec.path in effective:
        return "override"
    if any(key in base_env for key in spec.env):
        return "config"
    return "default"


def entries(
    cfg: Any,
    file_overrides: Mapping[str, Any],
    effective: Mapping[str, Any],
    base_env: Mapping[str, str] | None,
    pending_restart: Iterable[str] = (),
) -> list[dict[str, Any]]:
    """`config.schema` 的 `entries`（页面对它一无所知，只按字段渲染）。"""
    base = base_env or {}
    pending = set(pending_restart)
    out: list[dict[str, Any]] = []
    for spec in SETTINGS:
        if spec.hidden:
            continue
        out.append(
            {
                "path": spec.path,
                "section": spec.section,
                "key": spec.key,
                "kind": spec.kind,
                "values": list(spec.values),
                "apply": spec.apply,
                "value": getattr(cfg, spec.attr, None),
                "source": _source(spec, file_overrides, effective, base),
                "writable": spec.writable,
                "locked_why": spec.locked_why,
                "pending_restart": spec.path in pending,
                "doc": spec.doc,
            }
        )
    return out


def schema(
    cfg: Any,
    *,
    file_overrides: Mapping[str, Any],
    effective: Mapping[str, Any],
    base_env: Mapping[str, str] | None,
    pending_restart: Sequence[str],
    overrides_path: Path | None,
    config_file: Path | None = None,
) -> dict[str, Any]:
    """`config.schema` 的 `result`。"""
    return {
        # 这一版桥的配置底是环境变量（systemd EnvironmentFile），没有 TOML 正本；
        # 如实报 null，让页面不去显示一个不存在的文件路径。
        "config_file": str(config_file) if config_file else None,
        "overrides_file": str(overrides_path) if overrides_path else None,
        "pending_restart": sorted(pending_restart),
        "entries": entries(
            cfg, file_overrides, effective, base_env, pending_restart
        ),
    }
