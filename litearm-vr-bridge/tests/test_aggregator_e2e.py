"""状态汇总服务 → 桥的 zenoh 会话：`vr_arm` / `vr_grip` 真的发得出来。

这条用例守的是上位机那三张卡（电机负载、MOS/线圈温度、夹爪）的数据源：
`status_aggregator.py` 用 **client** 模式连桥的监听端点（不是自己听 17449），
把只读轮询到的状态按臂发到 `litearm/v4/{arm}/vr_arm` 与 `vr_grip`。

出进程跑：聚合器是现场独立进程（桥托管时也是），而且同进程多会话在 zenoh-python
里有已知的订阅投递问题（见 `test_ctl.TeleopWrapperLifecycleTest._ctl` 的注释）。
"""

from __future__ import annotations

import asyncio
import json
import sys
import unittest
from pathlib import Path

from litearm_vr_bridge import protocol  # noqa: F401  确认包可导入

sys.path.insert(0, str(Path(__file__).resolve().parent))
from helpers import (  # noqa: E402
    FakeFollowServer,
    free_port,
    open_test_session,
    zenoh_endpoint,
)

FOLLOW_DIR = Path(__file__).resolve().parents[2] / "litearm-vr-follow"
AGGREGATOR = FOLLOW_DIR / "status_aggregator.py"


class FakeGripperServer:
    """夹爪服务的最小回包：`status` → 一条 `GripperStatus` 形状的 JSON。"""

    def __init__(self, *, tau: float = 0.2, position_mm: float = 12.0) -> None:
        self.tau = tau
        self.position_mm = position_mm
        self.server: asyncio.AbstractServer | None = None
        self.port = 0

    async def start(self) -> int:
        self.server = await asyncio.start_server(self._handle, "127.0.0.1", 0)
        self.port = int(self.server.sockets[0].getsockname()[1])
        return self.port

    async def stop(self) -> None:
        if self.server is not None:
            self.server.close()
            await self.server.wait_closed()
            self.server = None

    async def _handle(self, reader: asyncio.StreamReader, writer: asyncio.StreamWriter) -> None:
        try:
            while True:
                line = await reader.readline()
                if not line:
                    break
                reply = {
                    "ok": True,
                    "connected": True,
                    "fresh": True,
                    "q": 0.1,
                    "tau": self.tau,
                    "enabled": True,
                    "position_mm": self.position_mm,
                    "ratio": 0.25,
                    "can": "can0",
                }
                writer.write((json.dumps(reply) + "\n").encode("utf-8"))
                await writer.drain()
        except (ConnectionResetError, BrokenPipeError):
            pass
        finally:
            try:
                writer.close()
            except Exception:  # noqa: BLE001
                pass


@unittest.skipUnless(
    AGGREGATOR.is_file(), f"聚合器脚本不在仓库里：{AGGREGATOR}"
)
class AggregatorOnBridgeSessionTest(unittest.IsolatedAsyncioTestCase):
    async def test_publishes_vr_arm_and_vr_grip_on_the_bridge_endpoint(self) -> None:
        endpoint = zenoh_endpoint(free_port())
        # 扮演"桥"：在监听端点上开一条 peer 会话（与桥同形）
        session = await asyncio.to_thread(open_test_session, listen=endpoint)

        arms: list[dict] = []
        grips: list[dict] = []

        def on_arm(sample) -> None:
            try:
                arms.append(json.loads(bytes(sample.payload)))
            except (ValueError, TypeError):
                pass

        def on_grip(sample) -> None:
            try:
                grips.append(json.loads(bytes(sample.payload)))
            except (ValueError, TypeError):
                pass

        arm_sub = await asyncio.to_thread(
            session.declare_subscriber, "litearm/v4/*/vr_arm", on_arm
        )
        grip_sub = await asyncio.to_thread(
            session.declare_subscriber, "litearm/v4/*/vr_grip", on_grip
        )

        follow = FakeFollowServer()
        await follow.start()
        gripper = FakeGripperServer()
        await gripper.start()

        proc = await asyncio.create_subprocess_exec(
            sys.executable, str(AGGREGATOR),
            "--arm", f"armA=127.0.0.1:{follow.port}",
            "--gripper", f"armA=can0@127.0.0.1:{gripper.port}",
            "--publish-hz", "20",
            "--zenoh-mode", "client",
            "--zenoh-connect", endpoint,
            "--quiet",
            cwd=str(FOLLOW_DIR),
            stdout=asyncio.subprocess.DEVNULL,
            stderr=asyncio.subprocess.DEVNULL,
        )
        try:
            loop = asyncio.get_running_loop()
            deadline = loop.time() + 12.0

            def live(samples: list[dict]) -> bool:
                return any(sample.get("connected") for sample in samples)

            # 第一拍可能是"尚未轮询成功"的占位（connected=false）；等到真数据
            while loop.time() < deadline and not (live(arms) and live(grips)):
                await asyncio.sleep(0.1)
            self.assertTrue(live(arms), "12s 内没有一帧 connected 的 vr_arm")
            self.assertTrue(live(grips), "12s 内没有一帧 connected 的 vr_grip")

            arm = next(sample for sample in reversed(arms) if sample.get("connected"))
            self.assertEqual(arm["state"], "holding")
            self.assertEqual(len(arm["q"]), 7)
            self.assertEqual(arm["device"], "armA")  # 没配串口，回退到臂身份

            grip = next(sample for sample in reversed(grips) if sample.get("connected"))
            self.assertAlmostEqual(grip["tau"], 0.2)
            self.assertAlmostEqual(grip["position_mm"], 12.0)
            self.assertEqual(grip["device"], "can0")  # 配置的 CAN 口
        finally:
            if proc.returncode is None:
                proc.terminate()
                try:
                    await asyncio.wait_for(proc.wait(), timeout=5.0)
                except asyncio.TimeoutError:
                    proc.kill()
                    await proc.wait()
            await gripper.stop()
            await follow.stop()
            arm_sub.undeclare()
            grip_sub.undeclare()
            await asyncio.to_thread(session.close)


if __name__ == "__main__":
    unittest.main()
