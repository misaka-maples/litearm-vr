from __future__ import annotations

import unittest

from litearm_vr_bridge import protocol


class ProtocolTopicsTest(unittest.TestCase):
    def test_topic_conventions(self) -> None:
        self.assertEqual(protocol.frame_topic("armA"), "litearm/v4/armA/vr_frame")
        self.assertEqual(protocol.status_topic("armA"), "litearm/v4/armA/vr_status")
        self.assertEqual(protocol.rpc_topic("armA"), "litearm/v4/armA/vr_rpc")
        self.assertEqual(protocol.joints_topic("armA"), "litearm/v4/armA/vr_joints")
        self.assertEqual(protocol.joints_topic("armB"), "litearm/v4/armB/vr_joints")


if __name__ == "__main__":
    unittest.main()
