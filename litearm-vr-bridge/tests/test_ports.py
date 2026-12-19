"""硬件口枚举与占用（`ports.py`）。"""

from __future__ import annotations

import os
import tempfile
import unittest
from pathlib import Path

from litearm_vr_bridge import ports
from litearm_vr_bridge.config import Config
from litearm_vr_bridge.manifest import ArmRecord, Manifest


class ListCandidatesTest(unittest.TestCase):
    def setUp(self) -> None:
        self._tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self._tmp.cleanup)
        self.dev = Path(self._tmp.name) / "dev"
        self.net = Path(self._tmp.name) / "net"
        (self.dev / "serial" / "by-id").mkdir(parents=True)
        self.net.mkdir()
        # 一个真实的字符设备不存在也能 resolve —— 用普通文件模拟目标
        target = self.dev / "ttyACM0"
        target.write_text("", encoding="utf-8")
        (self.dev / "serial" / "by-id" / "usb-STMicro-if00").symlink_to(target)
        (self.dev / "ttyACM0").write_text("", encoding="utf-8")
        (self.dev / "ttyUSB3").write_text("", encoding="utf-8")
        (self.net / "can0").mkdir()
        (self.net / "can0" / "type").write_text("280\n", encoding="utf-8")
        (self.net / "eth0").mkdir()
        (self.net / "eth0" / "type").write_text("1\n", encoding="utf-8")

    def test_by_id_is_stable_and_direct_name_is_not_duplicated(self) -> None:
        found = ports.list_candidates(dev_root=self.dev, net_root=self.net)
        by_path = {item["path"]: item for item in found}
        by_id = str(self.dev / "serial" / "by-id" / "usb-STMicro-if00")
        self.assertEqual(by_path[by_id]["kind"], "by-id")
        self.assertTrue(by_path[by_id]["stable"])
        # 同一个设备不重复列成 ttyACM0
        self.assertNotIn(str(self.dev / "ttyACM0"), by_path)
        self.assertEqual(by_path[str(self.dev / "ttyUSB3")]["kind"], "serial")
        self.assertEqual(by_path["can0"]["kind"], "can")
        self.assertNotIn("eth0", by_path)


class FindOwnersTest(unittest.TestCase):
    def setUp(self) -> None:
        self._tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self._tmp.cleanup)
        self.root = Path(self._tmp.name)
        self.dev = self.root / "dev" / "ttyACM0"
        self.dev.parent.mkdir(parents=True)
        self.dev.write_text("", encoding="utf-8")
        self.proc = self.root / "proc"
        fd = self.proc / "1234" / "fd"
        fd.mkdir(parents=True)
        (self.proc / "1234" / "comm").write_text("follow_server\n", encoding="utf-8")
        os.symlink(self.dev, fd / "0")
        # 另一个进程开了同一个设备：受管进程优先
        fd2 = self.proc / "4321" / "fd"
        fd2.mkdir(parents=True)
        (self.proc / "4321" / "comm").write_text("cat\n", encoding="utf-8")
        os.symlink(self.dev, fd2 / "3")

    def test_find_by_real_path(self) -> None:
        owners = ports.find_owners([str(self.dev)], proc_root=self.proc)
        self.assertEqual(owners[str(self.dev)]["pid"], 1234)

    def test_prefer_managed_pid(self) -> None:
        owners = ports.find_owners(
            [str(self.dev)], proc_root=self.proc, prefer_pids=[4321]
        )
        self.assertEqual(owners[str(self.dev)]["pid"], 4321)

    def test_unreadable_proc_is_skipped(self) -> None:
        (self.proc / "9999").mkdir()
        owners = ports.find_owners([str(self.dev)], proc_root=self.proc)
        self.assertEqual(owners[str(self.dev)]["pid"], 1234)


class DescribeTest(unittest.TestCase):
    def test_describe_attaches_owner_and_usage(self) -> None:
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        root = Path(tmp.name)
        dev = root / "dev" / "ttyACM0"
        dev.parent.mkdir(parents=True)
        dev.write_text("", encoding="utf-8")
        net = root / "net"
        net.mkdir()
        (net / "can0").mkdir()
        (net / "can0" / "type").write_text("280\n", encoding="utf-8")
        proc = root / "proc"
        fd = proc / "77" / "fd"
        fd.mkdir(parents=True)
        (proc / "77" / "comm").write_text("follow_server\n", encoding="utf-8")
        os.symlink(dev, fd / "0")

        from litearm_vr_bridge.manifest import EffectorRecord

        cfg = Config(follow_mode="stm32")
        manifest = Manifest(
            None,
            {
                "armA": ArmRecord(
                    "armA", "left", str(dev), "record", "2026-01-01T00:00:00+00:00"
                )
            },
            effectors={
                "armA": EffectorRecord(
                    "armA", "gripper", "can0", "127.0.0.1:9003", "record", "2026-01-01T00:00:00+00:00"
                )
            },
        )

        class Supervision:
            def details(self):
                return {"follow_server": {"pid": 77}}

        result = ports.describe(
            cfg, Supervision(), manifest,
            dev_root=root / "dev", net_root=net, proc_root=proc,
        )
        self.assertEqual(result["mode"], "stm32")
        by_path = {item["path"]: item for item in result["ports"]}
        self.assertEqual(by_path[str(dev)]["owner"], "follow_server")
        self.assertEqual(by_path[str(dev)]["pid"], 77)
        self.assertEqual(by_path[str(dev)]["used_by"], "armA")
        self.assertEqual(by_path["can0"]["owner"], None)
        self.assertEqual(by_path["can0"]["used_by"], "armA.gripper")


if __name__ == "__main__":
    unittest.main()
