"""硬件口枚举与占用（`ports.list`）。

上位机为什么要问**桥**：默认同机、允许跨机。上位机那台机器上枚举出来的
`/dev/ttyACM*` 与真正插着机械臂的那台毫无关系 —— 列得越多，越容易挑一个"本机看着对、
现场其实不存在"的名字。所以候选口与"谁占着它"都在桥这台上算。

枚举规则：

| 类型 | 来源 | `kind` |
| --- | --- | --- |
| 稳定的串口名 | `/dev/serial/by-id/*`（符号链接） | `by-id` |
| 会漂的串口名 | `/dev/ttyACM*`、`/dev/ttyUSB*`（by-id 已覆盖的不重复列） | `serial` |
| CAN 口 | `/sys/class/net/*/type == 280`（ARPHRD_CAN） | `can` |

占用（`owner` / `pid`）：扫 `/proc/<pid>/fd/*` 的符号链接，按**真实路径**对上。
只能看见同一用户能读的进程（桥自己拉起的 follow / gripper / teleop 都在其中）；
别的用户占着这个口时 `owner` 是 `null` —— 那不是"没人占"，是"我们看不见"。
CAN 口没有可扫的 fd，`owner` 一律是 `null`，但 `used_by` 会说这条口在映射里是给谁的。

`used_by` 来自桥的臂映射记录（不是占用）：`armA` = 这条臂的串口，
`armA.gripper` = 这条臂那个夹爪的 CAN 口。
"""

from __future__ import annotations

import os
from pathlib import Path
from typing import Any, Iterable, Mapping

__all__ = ["CAN_ARPHRD_TYPE", "list_candidates", "find_owners", "describe"]

#: Linux 里 CAN 接口的 ARPHRD 类型号（`include/uapi/linux/if_arp.h`）。
CAN_ARPHRD_TYPE = 280

_SERIAL_GLOBS = ("ttyACM*", "ttyUSB*", "ttyCH341USB*")


def list_candidates(
    *,
    dev_root: Path = Path("/dev"),
    net_root: Path = Path("/sys/class/net"),
) -> list[dict[str, Any]]:
    """候选口：by-id 优先（稳定），然后是裸设备名，最后是 CAN。"""
    out: list[dict[str, Any]] = []
    seen_real: set[str] = set()

    by_id = dev_root / "serial" / "by-id"
    if by_id.is_dir():
        try:
            entries = sorted(by_id.iterdir())
        except OSError:
            entries = []
        for entry in entries:
            try:
                real = str(entry.resolve())
            except OSError:
                real = ""
            if real:
                seen_real.add(real)
            out.append({"path": str(entry), "kind": "by-id", "stable": True})

    for pattern in _SERIAL_GLOBS:
        try:
            entries = sorted(dev_root.glob(pattern))
        except OSError:
            entries = []
        for entry in entries:
            try:
                real = str(entry.resolve())
            except OSError:
                real = str(entry)
            if real in seen_real:
                continue
            out.append({"path": str(entry), "kind": "serial", "stable": False})

    if net_root.is_dir():
        try:
            entries = sorted(net_root.iterdir())
        except OSError:
            entries = []
        for entry in entries:
            try:
                kind = int((entry / "type").read_text(encoding="utf-8").strip())
            except (OSError, ValueError):
                continue
            if kind == CAN_ARPHRD_TYPE:
                out.append({"path": entry.name, "kind": "can", "stable": True})

    return out


def _aliases(path: str) -> set[str]:
    """一个路径的几种写法：原名、绝对路径、解析后的真实路径。

    by-id 是符号链接（`/dev/serial/by-id/...` → `/dev/ttyACM0`），两边都要能对上。
    """
    out = {path}
    expanded = os.path.expanduser(path)
    out.add(expanded)
    try:
        out.add(os.path.realpath(expanded))
    except OSError:
        pass
    return out


def find_owners(
    paths: Iterable[str],
    *,
    proc_root: Path = Path("/proc"),
    prefer_pids: Iterable[int] = (),
) -> dict[str, dict[str, Any]]:
    """`{路径: {"pid": int, "name": str}}` —— 谁开着这个设备。

    `prefer_pids` 里的是桥自己拉起的受管进程：同一个口被几个进程打开时，
    优先报它们（那才是"这条 follow 占着串口"的答案），否则报最先看到的那个。
    """
    targets: dict[str, set[str]] = {}
    for path in paths:
        targets[path] = _aliases(path)
    if not targets:
        return {}

    preferred = set(int(pid) for pid in prefer_pids)
    result: dict[str, dict[str, Any]] = {}

    try:
        pids = sorted(
            (entry for entry in proc_root.iterdir() if entry.name.isdigit()),
            key=lambda entry: int(entry.name),
        )
    except OSError:
        return result

    for pid_dir in pids:
        pid = int(pid_dir.name)
        fd_dir = pid_dir / "fd"
        try:
            fds = list(fd_dir.iterdir())
        except OSError:
            # 不是我们的进程 / 已退出 / 权限不够 —— 跳过，别把它当成"没人占"
            continue
        name: str | None = None
        for fd in fds:
            try:
                link = os.readlink(fd)
            except OSError:
                continue
            if link.endswith(" (deleted)"):
                link = link[: -len(" (deleted)")]
            real = os.path.realpath(link)
            for path, aliases in targets.items():
                if link not in aliases and real not in aliases:
                    continue
                current = result.get(path)
                if current is not None and current["pid"] in preferred:
                    continue
                if current is not None and pid not in preferred:
                    continue
                if name is None:
                    try:
                        name = (pid_dir / "comm").read_text(encoding="utf-8").strip()
                    except OSError:
                        name = "?"
                result[path] = {"pid": pid, "name": name}
    return result


def describe(
    cfg: Any,
    supervision: Any = None,
    manifest: Any = None,
    *,
    dev_root: Path = Path("/dev"),
    net_root: Path = Path("/sys/class/net"),
    proc_root: Path = Path("/proc"),
) -> dict[str, Any]:
    """`ports.list` 的 `result`：`{mode, ports: [...]}`（形状与上位机 `--fake` 一致）。"""
    candidates = list_candidates(dev_root=dev_root, net_root=net_root)
    paths = [str(item["path"]) for item in candidates]

    pid_names: dict[int, str] = {}
    if supervision is not None:
        for name, detail in supervision.details().items():
            pid = detail.get("pid")
            if isinstance(pid, int):
                pid_names[pid] = name
    owners = find_owners(paths, proc_root=proc_root, prefer_pids=pid_names)

    used_by: dict[str, str] = {}

    def _mark(path: str, label: str) -> None:
        # by-id 是符号链接：记录里写的与候选口列的可能是两种写法，都认
        for alias in _aliases(path):
            used_by.setdefault(alias, label)

    if manifest is not None:
        record = manifest.record_for(cfg)
        if record is not None:
            if record.device:
                _mark(record.device, record.arm_id)
            eff = manifest.effector(record.arm_id) if hasattr(manifest, "effector") else None
            if eff is not None and eff.device:
                _mark(eff.device, f"{record.arm_id}.{eff.kind or 'gripper'}")

    ports: list[dict[str, Any]] = []
    for item in candidates:
        path = str(item["path"])
        owner = owners.get(path)
        entry: dict[str, Any] = dict(item)
        entry["owner"] = pid_names.get(owner["pid"], owner["name"]) if owner else None
        entry["pid"] = owner["pid"] if owner else None
        label = used_by.get(path) or used_by.get(os.path.realpath(path))
        if label is not None:
            entry["used_by"] = label
        ports.append(entry)

    return {"mode": cfg.follow_mode, "ports": ports}
