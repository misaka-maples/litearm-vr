"""臂与末端执行器映射记录（`arms.set`）。

这份记录落盘在 `~/.config/litearm-vr-bridge/arms.json`：
  * `arms`（`ArmRecord`）只存机械臂本身（`side` / 串口或 CAN 口 / 来源 / 确认时间）；
  * `effectors`（`EffectorRecord`）独立存储槽位对应的末端设备（`kind` / CAN 或设备口 /
    远端端点 / 来源 / 确认时间）。

兼容旧版 v1 `arms.<id>.gripper` 字段：加载时自动迁移到 `effectors.<id>`，`view()`
同时保留顶层 `effector` 与兼容字段 `gripper`（供外部 `litearm-studio` 使用），
`arms.set` 同时接受新表 `effectors` 与旧表 `grippers`。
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

__all__ = ["ArmRecord", "EffectorRecord", "Manifest", "ManifestError", "PreparedArms"]


class ManifestError(ValueError):
    """映射不合规（空值、同名口、未知臂）。消息直接给操作员看。"""


@dataclass(frozen=True)
class ArmRecord:
    """一条臂的硬件映射（与末端执行器解耦）。"""

    arm_id: str
    side: str = ""
    device: str = ""
    source: str = "config"
    confirmed_at: str | None = None

    def to_dict(self) -> dict[str, Any]:
        return {
            "side": self.side,
            "device": self.device,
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
            source=source,
            confirmed_at=str(confirmed) if confirmed else None,
        )


@dataclass(frozen=True)
class EffectorRecord:
    """一个槽位上的独立末端执行器记录（夹爪 / 灵巧手 / 自定义插件）。"""

    slot: str
    kind: str = "gripper"
    device: str = ""
    endpoint: str = ""
    source: str = "config"
    confirmed_at: str | None = None

    def to_dict(self) -> dict[str, Any]:
        return {
            "kind": self.kind,
            "device": self.device,
            "endpoint": self.endpoint,
            "source": self.source,
            "confirmed_at": self.confirmed_at,
        }

    @classmethod
    def from_dict(cls, slot: str, data: Any) -> "EffectorRecord":
        if not isinstance(data, dict):
            return cls(slot=slot)
        source = str(data.get("source") or "config")
        if source not in ("config", "record"):
            source = "config"
        confirmed = data.get("confirmed_at")
        return cls(
            slot=slot,
            kind=str(data.get("kind") or "gripper"),
            device=str(data.get("device") or ""),
            endpoint=str(data.get("endpoint") or ""),
            source=source,
            confirmed_at=str(confirmed) if confirmed else None,
        )


class PreparedArms(dict[str, ArmRecord]):
    """`Manifest.prepare()` 的返回值：按臂 dict 使用，同时携带解耦的 `effectors`。"""

    def __init__(
        self,
        arms: Mapping[str, ArmRecord],
        effectors: Mapping[str, EffectorRecord],
    ) -> None:
        super().__init__(arms)
        self.effectors: dict[str, EffectorRecord] = dict(effectors)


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
    """一台机器上所有臂与末端执行器的映射记录 + 落盘 / 生效。"""

    def __init__(
        self,
        path: Path | None,
        records: Mapping[str, ArmRecord],
        effectors: Mapping[str, EffectorRecord] | None = None,
    ) -> None:
        self.path = path
        self._records = dict(records)
        self._effectors: dict[str, EffectorRecord] = dict(effectors or {})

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
                source="config",
                confirmed_at=None,
            )
        }
        effectors: dict[str, EffectorRecord] = {}
        eff_kind = getattr(cfg, "effector_kind", "none") or "none"
        eff_endpoint = getattr(cfg, "effector_remote", "") or getattr(cfg, "gripper_endpoint", "")
        if cfg.gripper_can or eff_kind != "none":
            effectors[arm_id] = EffectorRecord(
                slot=arm_id,
                kind=(eff_kind if eff_kind != "none" else "gripper"),
                device=cfg.gripper_can,
                endpoint=(eff_endpoint if eff_kind != "none" else cfg.gripper_endpoint),
                source="config",
                confirmed_at=None,
            )

        if resolved is not None:
            file_arms, file_effs = _read_file(resolved, known=set(records))
            for key, record in file_arms.items():
                base = records[key]
                records[key] = replace(
                    record,
                    side=cfg.arm_side if key == arm_id else (record.side or base.side),
                    device=record.device or base.device,
                )
            for slot, eff in file_effs.items():
                base_eff = effectors.get(slot)
                if base_eff is None:
                    effectors[slot] = eff
                else:
                    effectors[slot] = replace(
                        eff,
                        kind=eff.kind or base_eff.kind,
                        device=eff.device or base_eff.device,
                        endpoint=eff.endpoint or base_eff.endpoint,
                    )
        return cls(resolved, records, effectors)

    def record(self, arm_id: str) -> ArmRecord | None:
        return self._records.get(arm_id)

    def effector(self, slot: str) -> EffectorRecord | None:
        return self._effectors.get(slot)

    def record_for(self, cfg: Any) -> ArmRecord | None:
        """这条臂在**当前 follow.mode 下**生效的记录。"""
        record = self._records.get(cfg.zenoh_arm_id)
        if record is None:
            return None
        device = _mode_device(record.device, cfg)
        return replace(record, device=device) if device != record.device else record

    @property
    def arm_ids(self) -> tuple[str, ...]:
        return tuple(self._records)

    def effector_view(self, cfg: Any) -> list[dict[str, Any]]:
        out: list[dict[str, Any]] = []
        for slot, eff in self._effectors.items():
            out.append(
                {
                    "slot": slot,
                    "kind": eff.kind,
                    "device": eff.device,
                    "endpoint": eff.endpoint or cfg.gripper_endpoint,
                    "source": eff.source,
                    "confirmed_at": eff.confirmed_at,
                }
            )
        return out

    def view(self, cfg: Any) -> list[dict[str, Any]]:
        """给回执 / 快照用的臂清单（保留兼容字段 `gripper` 供外部 Studio 使用）。"""
        follow = cfg.follow_endpoint
        out: list[dict[str, Any]] = []
        for record in self._records.values():
            eff = self._effectors.get(record.arm_id)
            gripper_device = (
                eff.device if (eff is not None and eff.kind == "gripper") else ""
            )
            eff_dict = eff.to_dict() if eff is not None else None
            out.append(
                {
                    "arm_id": record.arm_id,
                    "side": record.side,
                    "device": _mode_device(record.device, cfg),
                    "gripper": gripper_device,
                    "effector": eff_dict,
                    "device_source": record.source,
                    "device_confirmed_at": record.confirmed_at,
                    "follow": follow,
                }
            )
        return out

    # ── 写（先准备、再落盘、最后提交 —— 任何一步失败都不改内存） ──────────
    def prepare(
        self,
        devices: Mapping[str, Any] | None,
        grippers: Mapping[str, Any] | None = None,
        *,
        effectors: Mapping[str, Any] | None = None,
    ) -> tuple[list[str], PreparedArms]:
        """校验并算出改动过的槽位；不合规抛 `ManifestError`。"""
        devices = {} if devices is None else devices
        grippers = {} if grippers is None else grippers
        effectors = {} if effectors is None else effectors
        if (
            not isinstance(devices, dict)
            or not isinstance(grippers, dict)
            or not isinstance(effectors, dict)
        ):
            raise ManifestError(
                "arms.set 的参数是表：devices（{臂身份: 串口}）、"
                "effectors（{槽位: {kind, device, endpoint}}）或兼容参数 grippers（{臂身份: CAN 口}）"
            )
        if not devices and not grippers and not effectors:
            raise ManifestError("arms.set 需要 devices 或 effectors/grippers 参数")

        unknown = sorted(
            str(key) for key in list(devices) + list(grippers) + list(effectors)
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

        eff_updates: dict[str, EffectorRecord] = {}
        for arm_id, value in grippers.items():
            if not isinstance(value, str) or not value.strip():
                raise ManifestError(
                    f"{arm_id} 的夹爪口是个空值：要么给它一个 CAN 口，要么这一次别动它"
                )
            base = self._effectors.get(arm_id, EffectorRecord(slot=arm_id, kind="gripper"))
            eff_updates[str(arm_id)] = replace(
                base,
                kind="gripper",
                device=value.strip(),
            )
        for slot, raw in effectors.items():
            if not isinstance(raw, dict):
                raise ManifestError(f"{slot} 的末端配置须是对象 {{kind, device, endpoint}}")
            base = self._effectors.get(slot, EffectorRecord(slot=slot, kind="gripper"))
            kind = str(raw.get("kind") if raw.get("kind") is not None else base.kind).strip() or "gripper"
            dev = raw.get("device")
            if dev is not None:
                if not isinstance(dev, str) or not dev.strip():
                    raise ManifestError(f"{slot} 的末端设备口是个空值")
                device = dev.strip()
            else:
                device = base.device
            ep = raw.get("endpoint")
            endpoint = str(ep).strip() if ep is not None else base.endpoint
            eff_updates[str(slot)] = replace(
                base,
                kind=kind,
                device=device,
                endpoint=endpoint,
            )

        effective_arms = {
            arm_id: updates.get(arm_id, record.device)
            for arm_id, record in self._records.items()
        }
        clash = _first_duplicate(value for value in effective_arms.values() if value)
        if clash is not None:
            raise ManifestError(
                f"同一个口被指给了两条臂（{clash}）：一个串口只能有一条 follow 开 —— "
                "选错会静默地让两条臂对调"
            )

        all_slots = set(self._effectors) | set(eff_updates)
        effective_effs = {
            slot: (eff_updates[slot] if slot in eff_updates else self._effectors[slot])
            for slot in sorted(all_slots)
        }
        grip_clash = _first_duplicate(
            eff.device for eff in effective_effs.values() if eff.device
        )
        if grip_clash is not None:
            raise ManifestError(
                f"同一个 CAN 口被指给了两个末端执行器（{grip_clash}）："
                "一个口只能开一个末端设备 —— 选错会静默地让两个设备对调"
            )

        changed_arms = {
            arm_id for arm_id, record in self._records.items()
            if effective_arms[arm_id] != record.device
        }
        changed_effs = {
            slot for slot, eff in effective_effs.items()
            if (prev := self._effectors.get(slot)) is None
            or eff.device != prev.device
            or eff.kind != prev.kind
            or eff.endpoint != prev.endpoint
        }
        changed = sorted(changed_arms | changed_effs)

        stamp = _now_iso()
        next_arms = dict(self._records)
        for arm_id in changed_arms:
            next_arms[arm_id] = replace(
                self._records[arm_id],
                device=effective_arms[arm_id],
                source="record",
                confirmed_at=stamp,
            )
        next_effs = dict(effective_effs)
        for slot in changed_effs:
            next_effs[slot] = replace(
                effective_effs[slot],
                source="record",
                confirmed_at=stamp,
            )
        return changed, PreparedArms(next_arms, next_effs)

    def save(
        self,
        records: Mapping[str, ArmRecord] | None = None,
        *,
        effectors: Mapping[str, EffectorRecord] | None = None,
    ) -> None:
        """原子写记录文件。失败抛 OSError（调用方转成回执错误）。"""
        if self.path is None:
            raise ManifestError("这台桥没有可写的臂映射记录文件（BRIDGE_MANIFEST_FILE 未设置）")
        data = records if records is not None else self._records
        if effectors is not None:
            eff_data = effectors
        elif isinstance(records, PreparedArms):
            eff_data = records.effectors
        else:
            eff_data = self._effectors
        payload: dict[str, Any] = {
            "version": 2,
            "arms": {arm_id: record.to_dict() for arm_id, record in data.items()},
            "effectors": {slot: eff.to_dict() for slot, eff in eff_data.items()},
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

    def commit(
        self,
        records: Mapping[str, ArmRecord],
        *,
        effectors: Mapping[str, EffectorRecord] | None = None,
    ) -> None:
        self._records = dict(records)
        if effectors is not None:
            self._effectors = dict(effectors)
        elif isinstance(records, PreparedArms):
            self._effectors = dict(records.effectors)

    # ── 生效：重建受管进程的命令行 ──────────────────────────────────────────
    def apply_to_processes(self, cfg: Any) -> dict[str, Any]:
        """把记录套进 `follow_server` / `status_aggregator` / `effector` 的命令行。"""
        specs = dict(cfg.processes)
        arm_id = cfg.zenoh_arm_id
        record = self.record_for(cfg)
        if record is None:
            return specs
        eff = self._effectors.get(arm_id)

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
            grip_can = eff.device if (eff is not None and eff.kind == "gripper") else ""
            grip_ep = (
                eff.endpoint if (eff is not None and eff.endpoint) else cfg.gripper_endpoint
            )
            argv = _replace_option(
                argv,
                "--gripper",
                _aggregator_gripper(arm_id, grip_can, grip_ep),
            )
            specs["status_aggregator"] = replace(aggregator, argv=argv)

        eff_spec = specs.get("effector")
        if (
            eff_spec is not None
            and eff_spec.kind == getattr(bridge_config, "KIND_EFFECTOR", "effector")
            and eff is not None
            and eff.endpoint
            and eff.kind in ("gripper", "hand")
        ):
            specs["effector"] = replace(
                eff_spec, argv=_replace_option(eff_spec.argv, "--effector-remote", eff.endpoint)
            )

        gripper_srv = specs.get("gripper_server")
        if (
            gripper_srv is not None
            and gripper_srv.kind == getattr(bridge_config, "KIND_GRIPPER", "gripper-server")
            and eff is not None
            and eff.kind == "gripper"
        ):
            argv = gripper_srv.argv
            if eff.endpoint:
                try:
                    ep_host, ep_port = bridge_config.parse_endpoint(
                        eff.endpoint, getattr(bridge_config, "DEFAULT_GRIPPER_PORT", 9003)
                    )
                except ValueError:
                    pass
                else:
                    if not bridge_config.is_local_host(ep_host):
                        specs.pop("gripper_server", None)
                        return specs
                    argv = _replace_option(argv, "--port", str(ep_port))
            if eff.device:
                argv = _replace_option(argv, "--can", eff.device)
            specs["gripper_server"] = replace(gripper_srv, argv=argv)
        return specs

    @staticmethod
    def _device_option(spec: Any) -> str | None:
        if spec.kind == bridge_config.KIND_FOLLOW_STM32:
            return "--port"
        if spec.kind == bridge_config.KIND_FOLLOW_SDK:
            return "--iface"
        return None


# ── 文件 ────────────────────────────────────────────────────────────────────
def _read_file(
    path: Path, *, known: set[str]
) -> tuple[dict[str, ArmRecord], dict[str, EffectorRecord]]:
    try:
        raw = path.read_text(encoding="utf-8")
    except FileNotFoundError:
        return {}, {}
    except OSError as exc:
        log.warning("臂映射记录读不出来（%s）：%s —— 按出厂默认处理", path, exc)
        return {}, {}
    try:
        data = json.loads(raw) if raw.strip() else {}
    except ValueError as exc:
        log.warning("臂映射记录不是 JSON（%s）：%s —— 按出厂默认处理", path, exc)
        return {}, {}
    if not isinstance(data, dict):
        log.warning("臂映射记录不是一个对象（%s），按出厂默认处理", path)
        return {}, {}

    arms_out: dict[str, ArmRecord] = {}
    effs_out: dict[str, EffectorRecord] = {}

    arms = data.get("arms")
    if isinstance(arms, dict):
        for arm_id, record_data in arms.items():
            if arm_id not in known:
                log.warning("臂映射记录里有本机不认识的臂 %r（%s），跳过", arm_id, path)
                continue
            arms_out[str(arm_id)] = ArmRecord.from_dict(str(arm_id), record_data)
            # Legacy v1 migration: arms.<id>.gripper -> effectors.<id>
            if isinstance(record_data, dict):
                legacy_grip = str(record_data.get("gripper") or "").strip()
                if legacy_grip:
                    src = str(record_data.get("source") or "config")
                    confirmed = record_data.get("confirmed_at")
                    effs_out[str(arm_id)] = EffectorRecord(
                        slot=str(arm_id),
                        kind="gripper",
                        device=legacy_grip,
                        source=src if src in ("config", "record") else "config",
                        confirmed_at=str(confirmed) if confirmed else None,
                    )

    effectors = data.get("effectors")
    if isinstance(effectors, dict):
        for slot, eff_data in effectors.items():
            if slot not in known:
                log.warning("末端映射记录里有本机不认识的槽位 %r（%s），跳过", slot, path)
                continue
            effs_out[str(slot)] = EffectorRecord.from_dict(str(slot), eff_data)

    return arms_out, effs_out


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
