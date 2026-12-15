"""臂映射记录：哪条串口接在哪条臂、夹爪在哪个 CAN 口（`arms.set`）。

这份记录是**落盘的、按臂存的**（默认 `~/.config/litearm-vr-bridge/arms.json`）：换一台
上位机连过来、桥重启，看到的都是同一份答案。这正是"每次开始遥操在界面上现选一遍"
做不到的 —— 而这条映射**填错不报错**：表现只是左手柄的解发给了右边那条臂，动作是错的、
看起来却在动。所以它必须看得见、改得动、并且记得住。

三层值分开报（上位机臂映射卡读的就是这个分工）：

    config   装机时写在 EnvironmentFile / 出厂默认里的
    record   操作员在界面上按实物确认过的（压过 config）
    真机     跟随服务真正打开的那个口（`vr_arm` / `vr_grip` 的 `device`）

**一条记录按臂存**：`device`（串口）与 `gripper`（CAN 口）是同一条的两个字段，
只改一样也走同一次保存。今天桥只认一条臂（`ZENOH_ARM_ID`）；文件格式按多臂写，
将来加臂不用换格式。

**它怎么生效**：跟随服务与汇总服务的命令行在进程启动那一刻冻下来。所以 `arms.set`
只在**受管进程都没在跑**时接受（忙时回 `Busy`），然后重建这两条命令行 ——
下一次 `teleop.start` 拉起的就是新口。记录本身已经落盘，重启桥也不会丢。

自定义命令（`FOLLOW_SERVER_CMD` / `STATUS_AGGREGATOR_CMD`）里的口桥改不了：
`arms.set` 会拒绝并点名，而不是落一份"界面看着改了、机器没改"的记录。
"""

from __future__ import annotations

import json
import logging
import os
import tempfile
from dataclasses import dataclass, replace
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Mapping

from . import config as bridge_config

log = logging.getLogger("litearm_vr_bridge.manifest")

__all__ = ["ArmRecord", "Manifest", "ManifestError"]


class ManifestError(ValueError):
    """映射不合规（空值、同名口、未知臂）。消息直接给操作员看。"""


@dataclass(frozen=True)
class ArmRecord:
    """一条臂的映射。`source` 是这两个口**是谁定的**（`config` / `record`）。"""

    arm_id: str
    side: str = ""
    device: str = ""
    gripper: str = ""
    source: str = "config"
    confirmed_at: str | None = None

    def to_dict(self) -> dict[str, Any]:
        return {
            "side": self.side,
            "device": self.device,
            "gripper": self.gripper,
            "source": self.source,
            "confirmed_at": self.confirmed_at,
        }

    @classmethod
    def from_dict(cls, arm_id: str, data: Any) -> "ArmRecord":
        if not isinstance(data, dict):
            return cls(arm_id=arm_id)
        source = str(data.get("source") or "config")
        if source not in ("config", "record"):
            source = "config"
        confirmed = data.get("confirmed_at")
        return cls(
            arm_id=arm_id,
            side=str(data.get("side") or ""),
            device=str(data.get("device") or ""),
            gripper=str(data.get("gripper") or ""),
            source=source,
            confirmed_at=str(confirmed) if confirmed else None,
        )


def _now_iso() -> str:
    return datetime.now(timezone.utc).replace(microsecond=0).isoformat()


def _config_device(cfg: Any) -> str:
    """出厂 / 部署时写的臂硬件口（sdk 模式是 CAN 接口）。"""
    if cfg.follow_mode == "sdk":
        return cfg.follow_can
    return cfg.follow_serial


def _mode_device(device: str, cfg: Any) -> str:
    """把记录里的口换成当前模式认的那种写法（见 `record_for`）。"""
    if cfg.follow_mode == "sdk":
        return cfg.follow_can if device.startswith("/") else device
    if device and not device.startswith("/"):
        return cfg.follow_serial
    return device


class Manifest:
    """一台机器上所有臂的映射记录 + 落盘/生效两件事。"""

    def __init__(
        self,
        path: Path | None,
        records: Mapping[str, ArmRecord],
    ) -> None:
        self.path = path
        self._records = dict(records)

    # ── 读 ──────────────────────────────────────────────────────────────────
    @classmethod
    def load(cls, cfg: Any, *, path: Path | None = None) -> "Manifest":
        """读记录；文件不在 / 坏了就用 config 推导出来的默认值（不拦启动）。"""
        resolved = cfg.manifest_path if path is None else path
        arm_id = cfg.zenoh_arm_id
        records = {
            arm_id: ArmRecord(
                arm_id=arm_id,
                side=cfg.arm_side,
                device=_config_device(cfg),
                gripper=cfg.gripper_can,
                source="config",
                confirmed_at=None,
            )
        }
        if resolved is not None:
            for key, record in _read_records(resolved, known=set(records)).items():
                base = records[key]
                # 文件里缺的字段回落到 config（手写的记录可能只写了 device）。
                # 当前这条臂的 side 以 config 为准：mount 改了、桥重启后，
                # arms.json 里旧的 side 不能继续盖住新构型（issue #31/#29）。
                records[key] = replace(
                    record,
                    side=cfg.arm_side if key == arm_id else (record.side or base.side),
                    device=record.device or base.device,
                    gripper=record.gripper or base.gripper,
                )
        return cls(resolved, records)

    def record(self, arm_id: str) -> ArmRecord | None:
        return self._records.get(arm_id)

    def record_for(self, cfg: Any) -> ArmRecord | None:
        """这条臂在**当前 follow.mode 下**生效的记录。

        记录里的"臂的口"是按保存那一刻的模式写下的（stm32 是串口路径，sdk 是 CAN
        口名）。现场换了 `follow.mode` 之后，旧写法不能直接塞进另一种模式的命令行
        （`--iface /dev/ttyACM0` 是当场就废的），也不能在界面上显示成"现在用的口"。
        """
        record = self._records.get(cfg.zenoh_arm_id)
        if record is None:
            return None
        device = _mode_device(record.device, cfg)
        return replace(record, device=device) if device != record.device else record

    @property
    def arm_ids(self) -> tuple[str, ...]:
        return tuple(self._records)

    def view(self, cfg: Any) -> list[dict[str, Any]]:
        """给回执/快照用的臂清单（与上位机 `--fake` 的 `_arm_view()` 同形）。

        `device` 用**当前 follow.mode 下生效**的写法，与快照、`ports.list` 和真正
        重建出来的命令行一致 —— 否则切了模式之后，回执会报一个命令里并不用的旧口。
        """
        follow = cfg.follow_endpoint
        return [
            {
                "arm_id": record.arm_id,
                "side": record.side,
                "device": _mode_device(record.device, cfg),
                "gripper": record.gripper,
                "device_source": record.source,
                "device_confirmed_at": record.confirmed_at,
                "follow": follow,
            }
            for record in self._records.values()
        ]

    # ── 写（先准备、再落盘、最后提交 —— 任何一步失败都不改内存） ──────────
    def prepare(
        self,
        devices: Mapping[str, Any] | None,
        grippers: Mapping[str, Any] | None,
    ) -> tuple[list[str], dict[str, ArmRecord]]:
        """校验并算出"改动过的那几条臂"；不合规抛 `ManifestError`。"""
        devices = {} if devices is None else devices
        grippers = {} if grippers is None else grippers
        if not isinstance(devices, dict) or not isinstance(grippers, dict):
            raise ManifestError(
                "arms.set 的参数是两张表：devices（{臂身份: 串口}）与 "
                "grippers（{臂身份: CAN 口}）"
            )
        if not devices and not grippers:
            raise ManifestError("arms.set 需要 devices 参数：{臂身份: 串口}")

        unknown = sorted(
            str(key) for key in list(devices) + list(grippers)
            if key not in self._records
        )
        if unknown:
            raise ManifestError(
                f"没有这几条臂：{'、'.join(unknown)}"
                f"（本机是 {'、'.join(self._records)}）"
            )

        updates: dict[str, str] = {}
        for arm_id, value in devices.items():
            if not isinstance(value, str) or not value.strip():
                raise ManifestError(f"{arm_id} 的串口是个空值：每条臂都得指认一个口")
            updates[str(arm_id)] = value.strip()
        grip_updates: dict[str, str] = {}
        for arm_id, value in grippers.items():
            if not isinstance(value, str) or not value.strip():
                raise ManifestError(
                    f"{arm_id} 的夹爪口是个空值：要么给它一个 CAN 口，要么这一次别动它"
                )
            grip_updates[str(arm_id)] = value.strip()

        # **按更新后**的整套查重：只改一条也能把两条臂改成同一个口，而那正是
        # "两条 follow 抢一个串口、谁也不报错"。
        effective = {
            arm_id: updates.get(arm_id, record.device)
            for arm_id, record in self._records.items()
        }
        clash = _first_duplicate(value for value in effective.values() if value)
        if clash is not None:
            raise ManifestError(
                f"同一个口被指给了两条臂（{clash}）：一个串口只能有一条 follow 开 —— "
                "选错会静默地让两条臂对调"
            )
        grip_effective = {
            arm_id: grip_updates.get(arm_id, record.gripper)
            for arm_id, record in self._records.items()
        }
        grip_clash = _first_duplicate(value for value in grip_effective.values() if value)
        if grip_clash is not None:
            raise ManifestError(
                f"同一个 CAN 口被指给了两个夹爪（{grip_clash}）："
                "一个口只能开一个夹爪 —— 选错会静默地让两个夹爪对调"
            )

        changed = sorted(
            arm_id for arm_id, record in self._records.items()
            if effective[arm_id] != record.device
            or grip_effective[arm_id] != record.gripper
        )
        next_records = dict(self._records)
        stamp = _now_iso()
        for arm_id in changed:
            # 确认过的口盖住装机默认（record 压 config）；口没变的那几条不动 ——
            # 顺手重写等于替操作员又签了一次字。
            next_records[arm_id] = replace(
                self._records[arm_id],
                device=effective[arm_id],
                gripper=grip_effective[arm_id],
                source="record",
                confirmed_at=stamp,
            )
        return changed, next_records

    def save(self, records: Mapping[str, ArmRecord] | None = None) -> None:
        """原子写记录文件。失败抛 OSError（调用方转成回执错误）。"""
        if self.path is None:
            raise ManifestError("这台桥没有可写的臂映射记录文件（BRIDGE_MANIFEST_FILE 未设置）")
        data = records if records is not None else self._records
        payload = {
            "version": 1,
            "arms": {arm_id: record.to_dict() for arm_id, record in data.items()},
        }
        text = json.dumps(payload, ensure_ascii=False, indent=2, sort_keys=True) + "\n"
        self.path.parent.mkdir(parents=True, exist_ok=True)
        tmp_name: str | None = None
        try:
            fd, tmp_name = tempfile.mkstemp(
                prefix=self.path.name + ".", suffix=".tmp", dir=self.path.parent
            )
            with os.fdopen(fd, "w", encoding="utf-8") as handle:
                handle.write(text)
                handle.flush()
                os.fsync(handle.fileno())
            os.replace(tmp_name, self.path)
            tmp_name = None
        finally:
            if tmp_name is not None:
                try:
                    os.unlink(tmp_name)
                except OSError:
                    pass

    def commit(self, records: Mapping[str, ArmRecord]) -> None:
        self._records = dict(records)

    # ── 生效：重建受管进程的命令行 ──────────────────────────────────────────
    def apply_to_processes(self, cfg: Any) -> dict[str, Any]:
        """把记录套进 `follow_server` / `status_aggregator` 的命令行。

        自定义命令（`kind == custom`）**不动**：那是操作员自己写的，桥改它等于把
        "界面上的口"和"真正开的口"拆成两件事。`arms.set` 在 Bridge 那边会先拒绝。
        """
        specs = dict(cfg.processes)
        arm_id = cfg.zenoh_arm_id
        record = self.record_for(cfg)
        if record is None:
            return specs

        follow = specs.get("follow_server")
        device = record.device
        device_flag = self._device_option(follow) if follow is not None else None
        if follow is not None and device_flag is not None and device:
            specs["follow_server"] = replace(
                follow, argv=_replace_option(follow.argv, device_flag, device)
            )

        aggregator = specs.get("status_aggregator")
        if aggregator is not None and aggregator.kind == bridge_config.KIND_AGGREGATOR:
            argv = _replace_option(
                aggregator.argv,
                "--arm",
                _aggregator_arm(arm_id, device, cfg.follow_endpoint),
            )
            argv = _replace_option(
                argv,
                "--gripper",
                _aggregator_gripper(arm_id, record.gripper, cfg.gripper_endpoint),
            )
            specs["status_aggregator"] = replace(aggregator, argv=argv)
        return specs

    @staticmethod
    def _device_option(spec: Any) -> str | None:
        if spec.kind == bridge_config.KIND_FOLLOW_STM32:
            return "--port"
        if spec.kind == bridge_config.KIND_FOLLOW_SDK:
            return "--iface"
        return None


# ── 文件 ────────────────────────────────────────────────────────────────────
def _read_records(path: Path, *, known: set[str]) -> dict[str, ArmRecord]:
    try:
        raw = path.read_text(encoding="utf-8")
    except FileNotFoundError:
        return {}
    except OSError as exc:
        log.warning("臂映射记录读不出来（%s）：%s —— 按出厂默认处理", path, exc)
        return {}
    try:
        data = json.loads(raw) if raw.strip() else {}
    except ValueError as exc:
        log.warning("臂映射记录不是 JSON（%s）：%s —— 按出厂默认处理", path, exc)
        return {}
    if not isinstance(data, dict):
        log.warning("臂映射记录不是一个对象（%s），按出厂默认处理", path)
        return {}
    arms = data.get("arms")
    if not isinstance(arms, dict):
        return {}
    out: dict[str, ArmRecord] = {}
    for arm_id, record_data in arms.items():
        if arm_id not in known:
            log.warning("臂映射记录里有本机不认识的臂 %r（%s），跳过", arm_id, path)
            continue
        out[str(arm_id)] = ArmRecord.from_dict(str(arm_id), record_data)
    return out


def _first_duplicate(values: Any) -> str | None:
    seen: set[str] = set()
    for value in values:
        if value in seen:
            return value
        seen.add(value)
    return None


def _replace_option(argv: tuple[str, ...], flag: str, value: str) -> tuple[str, ...]:
    """把 `--flag 值` / `--flag=值` 换成新值；没有就追加。"""
    out = list(argv)
    for index, token in enumerate(out):
        if token == flag:
            if index + 1 < len(out) and not out[index + 1].startswith("--"):
                out[index + 1] = value
            else:
                out.insert(index + 1, value)
            return tuple(out)
        if token.startswith(flag + "="):
            out[index] = f"{flag}={value}"
            return tuple(out)
    out += [flag, value]
    return tuple(out)


def _aggregator_arm(arm_id: str, device: str, follow_endpoint: str) -> str:
    """`ARM_ID=[接口@]HOST:PORT`（`status_aggregator._parse_device` 的格式）。"""
    if device:
        return f"{arm_id}={device}@{follow_endpoint}"
    return f"{arm_id}={follow_endpoint}"


def _aggregator_gripper(arm_id: str, can: str, endpoint: str) -> str:
    if not can:
        return "none"
    if not endpoint:
        return "none"
    return f"{arm_id}={can}@{endpoint}"
