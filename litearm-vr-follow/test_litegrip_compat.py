#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""`litegrip_compat.py` 与随包 SDK 的回归测试（纯 stdlib，不需要硬件/CAN）。

守的是「换 SDK 版本，控制环一行不用改」这件事：

  1. `vendor/litegrip` 与 VENDORED.md 记录的 commit 逐字节一致（树哈希）。
  2. 干净解释器里默认加载的是随包副本，而不是 site-packages 里的旧版。
  3. 兼容层补回 1.x 的 `send_mit_frame` / `poll` / `rad_to_openness`，
     并原样转发其余属性（`config` 等）。
  4. `rad_to_openness` 的符号约定与 `get_state.position_mm` 一致（正反装都对）。

用法: python3 test_litegrip_compat.py
"""
import hashlib
import os
import pathlib
import subprocess
import sys
import types

HERE = pathlib.Path(__file__).resolve().parent
VENDOR = HERE / "vendor"
TREE_HASH = "385fa02399e601938d2b9d8cd8a957f0e4092691d6ff3cd8f4e444fb6aac96ec"

sys.path.insert(0, str(HERE))
import litegrip_compat  # noqa: E402


def _tree_hash(root: pathlib.Path) -> str:
    h = hashlib.sha256()
    for p in sorted(root.rglob("*")):
        if not p.is_file() or "__pycache__" in p.parts or p.name == "VENDORED.md":
            continue
        h.update((p.relative_to(root).as_posix() + "\n").encode())
        h.update(p.read_bytes())
    return h.hexdigest()


def test_vendored_tree_is_pinned():
    """1：随包 SDK 必须与 VENDORED.md 的树哈希一致（任何手改都会被抓到）。"""
    actual = _tree_hash(VENDOR / "litegrip")
    assert actual == TREE_HASH, (
        "vendor/litegrip 与 VENDORED.md 记录的 commit 不一致：\n"
        "  期望 %s\n  实际 %s\n"
        "换 SDK 请按 VENDORED.md 的 re-vendor 步骤整目录替换，不要手改。" % (
            TREE_HASH, actual))
    print("[1] vendor/litegrip 树哈希一致：%s" % actual[:16])


def test_clean_import_uses_vendor():
    """2：干净子进程里，SDK 应从 vendor/ 加载，且没有 teleop 子模块。"""
    env = dict(os.environ)
    env.pop("LITEGRIP_SDK", None)
    code = (
        "import litegrip_compat, litegrip, os, sys\n"
        "print(os.path.realpath(litegrip.__file__))\n"
        "print(int(os.path.exists(os.path.join(os.path.dirname(litegrip.__file__),"
        " 'teleop.py'))))\n"
    )
    out = subprocess.run([sys.executable, "-c", code], cwd=str(HERE), env=env,
                         capture_output=True, text=True, check=True).stdout.split()
    path, has_teleop = out[0], out[1]
    root = os.path.realpath(VENDOR / "litegrip") + os.sep
    assert path.startswith(root), "SDK 没有从 vendor/ 加载：%s" % path
    assert has_teleop == "0", "新版 SDK 不应再带 teleop.py"
    print("[2] 干净解释器加载的是随包 SDK：%s（无 teleop）"
          % os.path.relpath(path, HERE))


def test_sdk_source_dir_fallbacks():
    """`LITEGRIP_SDK` 无效时回落到 vendor/；显式有效时优先。"""
    saved = os.environ.get("LITEGRIP_SDK")
    try:
        os.environ["LITEGRIP_SDK"] = "/nonexistent/litegrip"
        assert litegrip_compat.sdk_source_dir() == str(VENDOR)
        import shutil
        import tempfile
        probe = tempfile.mkdtemp(prefix="litegrip-sdk-probe-")
        try:
            os.makedirs(os.path.join(probe, "litegrip"))
            pathlib.Path(probe, "litegrip", "__init__.py").write_text("")
            os.environ["LITEGRIP_SDK"] = probe
            assert litegrip_compat.sdk_source_dir() == probe
        finally:
            shutil.rmtree(probe, ignore_errors=True)
    finally:
        if saved is None:
            os.environ.pop("LITEGRIP_SDK", None)
        else:
            os.environ["LITEGRIP_SDK"] = saved
    print("[3] LITEGRIP_SDK 优先级与坏路径回落都正确")


def _new_gripper():
    # 构造只读出厂标定、不碰 CAN（新版 SDK 的构造函数不连总线）。
    return litegrip_compat.LiteGrip(channel="can0", can_id=0x08, mst_id=None,
                                    disable_on_disconnect=True)


def test_wrapper_restores_1x_entry_points():
    """3：包装层补回 send_mit_frame / poll，其余属性原样转发。"""
    g = _new_gripper()
    assert hasattr(g, "send_mit_frame") and hasattr(g, "poll")
    assert not hasattr(g._sdk, "poll"), "新 SDK 上不该有 poll，测的正是补回"
    assert g.config is g._sdk.config, "config 应原样转发"

    # 未连接：发帧返回 False，原因通过 last_send_error 透出（1.x 契约）。
    assert g.send_mit_frame(0.0, 0.0, 0.0) is False
    assert isinstance(g.last_send_error, litegrip_compat.LiteGripError)

    # poll 在未连接时返回 False（不抛异常）。
    assert g.poll(0.0) is False

    # 新版 SDK 的入口是私有的：包装层必须打到 _send_mit_frame 上。
    calls = []

    def _record(q, kp, kd, dq=0.0, tau=0.0):
        calls.append((q, kp, kd, dq, tau))
        return True

    g._sdk._send_mit_frame = _record
    assert g.send_mit_frame(1.0, 2.0, 3.0, 4.0, 5.0) is True
    assert calls == [(1.0, 2.0, 3.0, 4.0, 5.0)], calls

    # poll 回落到 CAN 层。
    class _Can:
        def __init__(self):
            self.calls = []

        def poll(self, timeout_s=0.0):
            self.calls.append(timeout_s)
            return True

    class _Lock:
        def __init__(self):
            self.entered = 0

        def __enter__(self):
            self.entered += 1

        def __exit__(self, *exc_info):
            return False

    can, lock = _Can(), _Lock()
    g._sdk._can = can
    g._sdk._io_lock = lock
    assert g.poll(0.25) is True and can.calls == [0.25], can.calls
    assert lock.entered == 1, "poll 必须与 SDK 的 _io_lock 互斥（TCP 线程也会读状态）"
    print("[4] send_mit_frame / poll（含 _io_lock）/ 属性转发都对齐 1.x")


def test_rad_to_openness_sign_convention():
    """4：正装/反装的归一化方向都与 get_state.position_mm 一致。"""

    class Normal:
        calibrated = True
        pos_closed_rad = 0.0
        pos_open_rad = -1.06
        rad_to_mm = 65.0

        @property
        def close_sign(self):
            return 1.0

    class Reverse:
        calibrated = True
        pos_closed_rad = -1.14
        pos_open_rad = 0.0
        rad_to_mm = 65.0

        @property
        def close_sign(self):
            return -1.0

    assert abs(litegrip_compat.travel_mm(Normal()) - 68.9) < 1e-9
    assert litegrip_compat.rad_to_openness(0.0, Normal()) == 0.0
    assert litegrip_compat.rad_to_openness(-1.06, Normal()) == 1.0
    assert abs(litegrip_compat.rad_to_openness(-0.53, Normal()) - 0.5) < 1e-9

    assert litegrip_compat.rad_to_openness(-1.14, Reverse()) == 0.0
    assert litegrip_compat.rad_to_openness(0.0, Reverse()) == 1.0
    # 行程为 0 时返回 0（不除零）。
    empty = types.SimpleNamespace(pos_closed_rad=0.0, pos_open_rad=0.0,
                                  rad_to_mm=65.0, close_sign=1.0)
    assert litegrip_compat.rad_to_openness(-0.5, empty) == 0.0
    print("[5] rad_to_openness 正装/反装/零行程都正确")


def main():
    test_vendored_tree_is_pinned()
    test_clean_import_uses_vendor()
    test_sdk_source_dir_fallbacks()
    test_wrapper_restores_1x_entry_points()
    test_rad_to_openness_sign_convention()
    print("litegrip_compat: 全部通过")
    return 0


if __name__ == "__main__":
    sys.exit(main())
