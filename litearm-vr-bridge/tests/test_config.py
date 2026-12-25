from __future__ import annotations

import tempfile
import unittest
from pathlib import Path
from unittest import mock

from litearm_vr_bridge.config import (
    DEFAULT_FOLLOW_TELEMETRY_TCP,
    DEFAULT_TELEOP_TELEMETRY_TCP,
    KIND_CUSTOM,
    KIND_FOLLOW_SDK,
    KIND_FOLLOW_STM32,
    KIND_RECORDER,
    KIND_TELEOP,
    RECORDER_PROCESS,
    TELEOP_RECORDER_SCRIPT,
    Config,
    ProcessSpec,
    build_recorder_spec,
    option_value,
    parse_endpoint,
    replace_viewer,
    repo_root,
    with_follow_telemetry,
    with_teleop_telemetry,
)

TELEOP_LAUNCHER = "submodules/litearm-vr-teleop/teleop/launch/run_teleop_webxr.py"
TELEOP_SCRIPT = "submodules/litearm-vr-teleop/teleop/scripts/ws_echo_server.py"
FOLLOW_LAUNCHER = "submodules/litearm-vr-follow/run_stm32_server.sh"
FOLLOW_SDK_LAUNCHER = "submodules/litearm-vr-follow/run_sdk_server.sh"
FOLLOW_SCRIPT = "submodules/litearm-vr-follow/arm_follow_server_stm32.py"
FOLLOW_SDK_SCRIPT = "submodules/litearm-vr-follow/arm_follow_server_sdk.py"


class ReplaceViewerTest(unittest.TestCase):
    """`teleop.start` 的按次 viewer 只换值，不动别的参数，也不替自定义命令加参数。"""

    def test_replaces_separate_token(self) -> None:
        self.assertEqual(
            replace_viewer(("python3", "launch.py", "--viewer", "gui", "--side"), "none"),
            ("python3", "launch.py", "--viewer", "none", "--side"),
        )

    def test_replaces_equals_form(self) -> None:
        self.assertEqual(
            replace_viewer(("python3", "launch.py", "--viewer=gui"), "none"),
            ("python3", "launch.py", "--viewer=none"),
        )

    def test_custom_command_without_the_flag_is_untouched(self) -> None:
        argv = ("bash", "run_fake_teleop.sh")
        self.assertEqual(replace_viewer(argv, "none"), argv)


class ParseEndpointTest(unittest.TestCase):
    def test_host_port(self) -> None:
        self.assertEqual(parse_endpoint("192.168.31.108:8765", 1), ("192.168.31.108", 8765))

    def test_scheme_and_path_ignored(self) -> None:
        self.assertEqual(parse_endpoint("ws://127.0.0.1:8766/ws", 1), ("127.0.0.1", 8766))

    def test_missing_port_uses_default(self) -> None:
        self.assertEqual(parse_endpoint("127.0.0.1", 9001), ("127.0.0.1", 9001))
        self.assertEqual(parse_endpoint("127.0.0.1:", 9001), ("127.0.0.1", 9001))

    def test_ipv6(self) -> None:
        self.assertEqual(parse_endpoint("[::1]:9001", 1), ("::1", 9001))

    def test_invalid_port_raises(self) -> None:
        with self.assertRaises(ValueError):
            parse_endpoint("127.0.0.1:abc", 1)

    def test_empty_raises(self) -> None:
        with self.assertRaises(ValueError):
            parse_endpoint("   ", 1)


class RepoRootTest(unittest.TestCase):
    def test_finds_this_repo(self) -> None:
        """从 src/litearm_vr_bridge/config.py 往上，第一个带 pyproject.toml 的就是仓库根。"""
        root = repo_root()
        assert root is not None
        self.assertTrue((root / "pyproject.toml").is_file())
        self.assertTrue((root / "src" / "litearm_vr_bridge").is_dir())

    def test_none_outside_a_repo(self) -> None:
        """以非 editable 方式装进 site-packages 时推不出来 —— 那时要靠 BRIDGE_ROOT。"""
        with tempfile.TemporaryDirectory() as tmp:
            deep = Path(tmp) / "lib" / "python3.13" / "site-packages" / "x.py"
            deep.parent.mkdir(parents=True)
            self.assertIsNone(repo_root(deep))


class ConfigFromEnvTest(unittest.TestCase):
    def setUp(self) -> None:
        self._tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self._tmp.cleanup)
        self.root = Path(self._tmp.name)
        for rel in (
            "submodules/litearm-vr-teleop/teleop/launch",
            "submodules/litearm-vr-teleop/teleop/scripts",
            "submodules/litearm-vr-follow",
        ):
            (self.root / rel).mkdir(parents=True)

    def env(self, **over: str) -> dict[str, str]:
        env = {"BRIDGE_ROOT": str(self.root)}
        env.update(over)
        return env

    def test_defaults(self) -> None:
        cfg = Config.from_env(self.env())
        self.assertEqual((cfg.bridge_host, cfg.bridge_port), ("0.0.0.0", 8765))
        self.assertEqual(cfg.teleop_endpoint, "127.0.0.1:8766")
        self.assertEqual(cfg.follow_endpoint, "127.0.0.1:9001")
        self.assertEqual(cfg.frame_warn_ms, 200.0)
        self.assertEqual(cfg.frame_fallback_ms, 500.0)
        self.assertEqual(cfg.status_hz, 10.0)
        self.assertEqual(cfg.arm_source, "follow_server")
        self.assertTrue(cfg.fallback_enabled)
        self.assertEqual(cfg.teleop_url, "ws://127.0.0.1:8766/")
        # 有仓库布局（submodule 就位）时，两个上游默认都受管
        self.assertEqual(set(cfg.processes), {"teleop", "follow_server"})
        self.assertEqual(cfg.repo_root, self.root)

    def test_env_overrides(self) -> None:
        cfg = Config.from_env(
            self.env(
                BRIDGE_PORT="8865",
                TELEOP_ENDPOINT="127.0.0.1:9766",
                FOLLOW_SERVER_ENDPOINT="192.168.31.139:9001",
                FRAME_WARN_MS="150",
                FRAME_FALLBACK_MS="400",
                STATUS_HZ="20",
                FALLBACK_ENABLED="0",
                LOG_LEVEL="debug",
                ARM_SOURCE="controller",
            )
        )
        self.assertEqual(cfg.bridge_port, 8865)
        self.assertEqual(cfg.teleop_endpoint, "127.0.0.1:9766")
        self.assertEqual(cfg.follow_endpoint, "192.168.31.139:9001")
        self.assertEqual(cfg.frame_warn_ms, 150.0)
        self.assertEqual(cfg.frame_fallback_ms, 400.0)
        self.assertEqual(cfg.status_hz, 20.0)
        self.assertFalse(cfg.fallback_enabled)
        self.assertEqual(cfg.log_level, "debug")
        self.assertEqual(cfg.arm_source, "controller")

    def test_invalid_numbers_fall_back_to_defaults(self) -> None:
        cfg = Config.from_env(self.env(BRIDGE_PORT="x", STATUS_HZ="abc"))
        self.assertEqual(cfg.bridge_port, 8765)
        self.assertEqual(cfg.status_hz, 10.0)

    # ── 默认命令：上游自己的启动脚本 ────────────────────────────────────────

    def test_default_commands_run_upstream_launchers(self) -> None:
        """桥调上游自己的 launcher，不自己拼 ws_echo_server.py 的命令行 ——
        找解释器 / source ROS2 / 起 rviz / 清残留 / 查端口都在那边。"""
        cfg = Config.from_env(self.env())

        teleop = cfg.processes["teleop"]
        self.assertEqual(
            teleop.argv,
            ("python3", str(self.root / TELEOP_LAUNCHER),
             "--host", "127.0.0.1", "--port", "8766",
             "--side",
             "--viewer", "gui",
             # 默认单臂侧装占 left 槽；未设置 TELEOP_ARM_HOST = 默认接本服务的 follow_server
             "--real", "--real-left", "127.0.0.1:9001"),
        )
        self.assertEqual(teleop.kind, KIND_TELEOP)
        self.assertEqual(teleop.probe_script, str(self.root / TELEOP_SCRIPT))

        follow = cfg.processes["follow_server"]
        self.assertEqual(cfg.follow_ctrl_mode, "jf")
        self.assertEqual(
            follow.argv,
            ("bash", str(self.root / FOLLOW_LAUNCHER),
             "--host", "127.0.0.1", "--tcp-port", "9001",
             "--mode", "jf", "--port", "/dev/ttyACM0"),
        )
        self.assertEqual(follow.kind, KIND_FOLLOW_STM32)
        self.assertEqual(follow.probe_script, str(self.root / FOLLOW_SCRIPT))

    def test_teleop_argv_is_the_upstream_contract(self) -> None:
        """传的是 launcher `--help` 那张表里的参数，不是我们自创的。

        上游 2026-10-15 起参数取代了环境变量，所以这里断言命令行，不断言 env。
        """
        argv = Config.from_env(self.env()).processes["teleop"].argv
        self.assertEqual(argv[argv.index("--host") + 1], "127.0.0.1")
        self.assertEqual(argv[argv.index("--port") + 1], "8766")
        self.assertEqual(argv[argv.index("--viewer") + 1], "gui")
        self.assertIn("--side", argv)
        self.assertNotIn("--upright", argv)
        self.assertNotIn("--dual", argv)
        self.assertNotIn("--ik", argv)  # 不设就用上游默认（pinocchio 微分 IK）
        self.assertNotIn("--hand", argv)
        self.assertNotIn("--metavr-py", argv)  # 留空 = launcher 自己解析

    def test_teleop_env_carries_no_launch_settings(self) -> None:
        """启动设置全走命令行，子进程 env 里不再有 WS_PORT/DUAL/REAL 那一套。"""
        env = Config.from_env(self.env()).processes["teleop"].env
        for key in ("WS_HOST", "WS_PORT", "VIEWER", "DUAL", "SIDE", "REAL",
                    "HAND", "GRIPPER", "IK"):
            self.assertNotIn(key, env)

    def test_teleop_endpoint_reaches_the_launcher(self) -> None:
        cfg = Config.from_env(self.env(TELEOP_ENDPOINT="127.0.0.1:9766"))
        argv = cfg.processes["teleop"].argv
        self.assertEqual(argv[argv.index("--port") + 1], "9766")

    def test_teleop_py_becomes_teleop_py_flag(self) -> None:
        cfg = Config.from_env(self.env(TELEOP_SERVER_PY="/opt/conda/envs/metavr-arm/bin/python"))
        argv = cfg.processes["teleop"].argv
        self.assertEqual(argv[argv.index("--metavr-py") + 1],
                         "/opt/conda/envs/metavr-arm/bin/python")

    def test_side_viewer_and_ik(self) -> None:
        cfg = Config.from_env(
            self.env(TELEOP_SIDE="1", TELEOP_VIEWER="rviz", TELEOP_IK="pybullet")
        )
        argv = cfg.processes["teleop"].argv
        self.assertIn("--side", argv)
        self.assertNotIn("--dual", argv)
        self.assertEqual(argv[argv.index("--viewer") + 1], "rviz")
        self.assertEqual(argv[argv.index("--ik") + 1], "pybullet")
        self.assertTrue(cfg.teleop_side)

    def test_empty_teleop_arm_host_keeps_sim_only(self) -> None:
        cfg = Config.from_env(self.env(TELEOP_ARM_HOST=""))
        argv = cfg.processes["teleop"].argv
        self.assertNotIn("--real", argv)
        self.assertNotIn("--real-left", argv)
        self.assertNotIn("--real-right", argv)

    def test_teleop_upright_single_arm_entry(self) -> None:
        cfg = Config.from_env(self.env(TELEOP_UPRIGHT="1"))
        argv = cfg.processes["teleop"].argv
        self.assertIn("--upright", argv)
        self.assertNotIn("--side", argv)
        self.assertNotIn("--dual", argv)
        self.assertEqual(argv[argv.index("--real-right") + 1], "127.0.0.1:9001")
        self.assertNotIn("--real-left", argv)
        # 正装单臂占 right 槽：快照的 arm.side 必须跟着报 "right"（issue #26），
        # 否则上位机的负载卡和 3D 预览会把它放到左臂。
        self.assertEqual(cfg.arm_side, "right")
        # `TELEOP_UPRIGHT=1` 也是"切成正装"，配置面不能还报水平侧装
        self.assertFalse(cfg.teleop_side)

    def test_teleop_side_zero_switches_to_upright(self) -> None:
        cfg = Config.from_env(self.env(TELEOP_SIDE="0"))
        argv = cfg.processes["teleop"].argv
        self.assertIn("--upright", argv)
        self.assertNotIn("--side", argv)
        self.assertEqual(argv[argv.index("--real-right") + 1], "127.0.0.1:9001")
        self.assertEqual(cfg.arm_side, "right")
        self.assertFalse(cfg.teleop_side)

    def test_teleop_dual_with_teleop_upright(self) -> None:
        cfg = Config.from_env(self.env(TELEOP_DUAL="1", TELEOP_UPRIGHT="1"))
        argv = cfg.processes["teleop"].argv
        self.assertIn("--dual", argv)
        self.assertIn("--upright", argv)
        self.assertNotIn("--side", argv)

    def test_machine_mount_override_controls_argv_and_side(self) -> None:
        cases = {
            "single_side": ({"--side"}, {"--dual", "--upright"}, "left", True),
            "single_upright": ({"--upright"}, {"--dual", "--side"}, "right", False),
            "dual_side": ({"--dual"}, {"--upright"}, "", None),
            "dual_upright": ({"--dual", "--upright"}, {"--side"}, "", None),
        }
        for mount, (must, must_not, side, teleop_side) in cases.items():
            with self.subTest(mount=mount):
                cfg = Config.from_env(self.env(), overrides={"machine.mount": mount})
                argv = cfg.processes["teleop"].argv
                self.assertTrue(must <= set(argv))
                self.assertFalse(must_not & set(argv))
                self.assertEqual(cfg.teleop_mount, mount)
                self.assertEqual(cfg.arm_side, side)
                if teleop_side is not None:
                    self.assertIs(cfg.teleop_side, teleop_side)

    def test_machine_mount_override_clears_stale_upright(self) -> None:
        cfg = Config.from_env(
            self.env(TELEOP_UPRIGHT="1"),
            overrides={"machine.mount": "single_side"},
        )
        argv = cfg.processes["teleop"].argv
        self.assertIn("--side", argv)
        self.assertNotIn("--upright", argv)
        self.assertEqual(cfg.teleop_mount, "single_side")

    def test_real_left_override(self) -> None:
        cfg = Config.from_env(self.env(TELEOP_REAL_LEFT="127.0.0.1:9002"))
        argv = cfg.processes["teleop"].argv
        self.assertEqual(argv[argv.index("--real-left") + 1], "127.0.0.1:9002")

    def test_hand_and_gripper_are_mutually_exclusive(self) -> None:
        cfg = Config.from_env(
            self.env(
                TELEOP_HAND="1",
                TELEOP_GRIPPER="1",
                TELEOP_GRIPPER_REMOTE="192.168.31.9:9100",
            )
        )
        self.assertTrue(cfg.effector_conflict)
        self.assertNotIn("effector", cfg.processes)

    def test_stm32_serial_and_ctrl_mode(self) -> None:
        cfg = Config.from_env(
            self.env(FOLLOW_SERVER_SERIAL="/dev/ttyUSB0", FOLLOW_SERVER_CTRL_MODE="mit")
        )
        follow = cfg.processes["follow_server"]
        self.assertEqual(follow.argv[follow.argv.index("--port") + 1], "/dev/ttyUSB0")
        self.assertEqual(follow.argv[follow.argv.index("--mode") + 1], "mit")

        js_cfg = Config.from_env(self.env(FOLLOW_SERVER_CTRL_MODE="js"))
        self.assertEqual(js_cfg.follow_ctrl_mode, "js")
        js_follow = js_cfg.processes["follow_server"]
        self.assertEqual(js_follow.argv[js_follow.argv.index("--mode") + 1], "js")

    def test_sdk_mode_and_dry_run(self) -> None:
        cfg = Config.from_env(
            self.env(FOLLOW_SERVER_MODE="sdk", FOLLOW_SERVER_CAN="can1",
                     FOLLOW_SERVER_DRY_RUN="1")
        )
        follow = cfg.processes["follow_server"]
        self.assertEqual(follow.argv, ("bash", str(self.root / FOLLOW_SDK_LAUNCHER),
                                       "--host", "127.0.0.1", "--tcp-port", "9001",
                                       "--iface", "can1", "--dry-run"))
        self.assertEqual(follow.kind, KIND_FOLLOW_SDK)
        self.assertEqual(follow.probe_script, str(self.root / FOLLOW_SDK_SCRIPT))

    def test_stm32_never_forwards_slew_limit_flags(self) -> None:
        for env_over in (
            {},
            {"FOLLOW_SERVER_NO_SLEW_LIMIT": "  "},
            {"FOLLOW_SERVER_NO_SLEW_LIMIT": "1"},
            {"FOLLOW_SERVER_NO_SLEW_LIMIT": "0"},
            {"FOLLOW_SERVER_MODE": "sdk", "FOLLOW_SERVER_NO_SLEW_LIMIT": "1"},
        ):
            argv = Config.from_env(self.env(**env_over)).processes["follow_server"].argv
            self.assertNotIn("--no-slew-limit", argv)
            self.assertNotIn("--slew-limit", argv)

    # ── 自定义命令与不托管 ──────────────────────────────────────────────────

    def test_explicit_commands_win(self) -> None:
        cfg = Config.from_env(
            self.env(TELEOP_CMD="python3 /tmp/other_server.py --port 8766 --no-viewer")
        )
        teleop = cfg.processes["teleop"]
        self.assertEqual(
            teleop.argv,
            ("python3", "/tmp/other_server.py", "--port", "8766", "--no-viewer"),
        )
        self.assertEqual(teleop.kind, KIND_CUSTOM)
        self.assertIsNone(teleop.probe_script)

    def test_blank_command_disables_process(self) -> None:
        cfg = Config.from_env(self.env(TELEOP_CMD="   "))
        self.assertNotIn("teleop", cfg.processes)
        self.assertIn("follow_server", cfg.processes)

    def test_without_repo_layout_nothing_is_managed(self) -> None:
        """推不出仓库根（非源码运行 / 没 init）时不猜路径，交给 *_CMD。"""
        with mock.patch("litearm_vr_bridge.config.repo_root", return_value=None):
            cfg = Config.from_env({})
        self.assertEqual(cfg.processes, {})
        self.assertIsNone(cfg.repo_root)

    def test_bridge_root_points_elsewhere(self) -> None:
        with mock.patch("litearm_vr_bridge.config.repo_root", return_value=Path("/nope")):
            cfg = Config.from_env(self.env())
        self.assertEqual(cfg.repo_root, self.root)
        self.assertEqual(cfg.processes["teleop"].argv[1], str(self.root / TELEOP_LAUNCHER))

    def test_real_arm_property(self) -> None:
        self.assertTrue(Config.from_env(self.env()).real_arm)
        self.assertFalse(Config.from_env(self.env(TELEOP_ARM_HOST="")).real_arm)
        self.assertTrue(
            Config.from_env(self.env(TELEOP_CMD="python3 /x.py --real")).real_arm
        )
        self.assertFalse(Config.from_env(self.env(TELEOP_CMD="")).real_arm)

    def test_process_label_shows_the_launcher(self) -> None:
        label = Config.from_env(self.env()).processes["teleop"].label()
        self.assertIn(TELEOP_LAUNCHER, label)
        self.assertIn("--port 8766", label)

    def test_split_repos_layout(self) -> None:
        """上游不在 submodule 里时，`TELEOP_REPO` / `FOLLOW_REPO` 指到各仓根。"""
        cfg = Config.from_env(
            {
                "TELEOP_REPO": "/opt/litearm-vr-teleop",
                "FOLLOW_REPO": "/opt/litearm-vr-follow",
            }
        )
        self.assertEqual(set(cfg.processes), {"teleop", "follow_server"})
        teleop = cfg.processes["teleop"].argv
        self.assertIn("/opt/litearm-vr-teleop/teleop/launch/run_teleop_webxr.py", teleop)
        follow = cfg.processes["follow_server"].argv
        self.assertIn("/opt/litearm-vr-follow/run_stm32_server.sh", follow)

    def test_repo_override_wins_over_submodule_layout(self) -> None:
        cfg = Config.from_env(self.env(TELEOP_REPO="/t", FOLLOW_REPO="/f"))
        self.assertIn("/t/teleop/launch/run_teleop_webxr.py",
                      cfg.processes["teleop"].argv)
        self.assertIn("/f/run_stm32_server.sh",
                      cfg.processes["follow_server"].argv)

    def test_teleop_dual_upright_flag(self) -> None:
        cfg = Config.from_env(self.env(TELEOP_DUAL="1", TELEOP_DUAL_UPRIGHT="1"))
        teleop = cfg.processes["teleop"].argv
        self.assertIn("--dual", teleop)
        self.assertIn("--upright", teleop)

    def test_teleop_upright_ignored_without_dual(self) -> None:
        cfg = Config.from_env(self.env(TELEOP_DUAL_UPRIGHT="1"))
        self.assertNotIn("--upright", cfg.processes["teleop"].argv)

    def test_hand_remote_flag_defaults_to_follow_host(self) -> None:
        cfg = Config.from_env(
            self.env(TELEOP_HAND="1", FOLLOW_SERVER_ENDPOINT="192.168.31.139:9001")
        )
        teleop = cfg.processes["teleop"].argv
        self.assertIn("--no-spawn-effector", teleop)
        self.assertIn("--hand", teleop)
        self.assertIn("--no-gripper", teleop)
        self.assertEqual(teleop[teleop.index("--hand-remote") + 1], "192.168.31.139:9004")
        eff = cfg.processes["effector"].argv
        self.assertIn("--effector", eff)
        self.assertEqual(eff[eff.index("--effector") + 1], "hand")
        self.assertEqual(eff[eff.index("--effector-remote") + 1], "192.168.31.139:9004")

    def test_hand_remote_flag_override(self) -> None:
        cfg = Config.from_env(self.env(TELEOP_HAND="1",
                                       TELEOP_HAND_REMOTE="10.0.0.9:9104"))
        teleop = cfg.processes["teleop"].argv
        self.assertEqual(teleop[teleop.index("--hand-remote") + 1], "10.0.0.9:9104")
        eff = cfg.processes["effector"].argv
        self.assertEqual(eff[eff.index("--effector-remote") + 1], "10.0.0.9:9104")

    def test_gripper_remote_flag_defaults_to_follow_host(self) -> None:
        cfg = Config.from_env(self.env(TELEOP_GRIPPER="1"))
        teleop = cfg.processes["teleop"].argv
        self.assertIn("--no-spawn-effector", teleop)
        self.assertIn("--gripper", teleop)
        self.assertIn("--no-hand", teleop)
        self.assertEqual(teleop[teleop.index("--gripper-remote") + 1], "127.0.0.1:9003")
        # 远端模式不再出现本地 CAN 参数
        self.assertNotIn("--gripper-can", teleop)
        self.assertNotIn("--gripper-can-id", teleop)
        eff = cfg.processes["effector"].argv
        self.assertEqual(eff[eff.index("--effector") + 1], "gripper")
        self.assertEqual(eff[eff.index("--effector-remote") + 1], "127.0.0.1:9003")

    def test_custom_effector_kind_none_and_cmd_overrides(self) -> None:
        custom_kind = Config.from_env(
            self.env(
                EFFECTOR_KIND="my_tool",
                EFFECTOR_DRIVER="pkg.mod:MyDriver",
                EFFECTOR_REMOTE="tcp://127.0.0.1:9999",
            )
        )
        teleop_argv = custom_kind.processes["teleop"].argv
        self.assertIn("--no-spawn-effector", teleop_argv)
        self.assertEqual(teleop_argv[teleop_argv.index("--effector") + 1], "my_tool")
        self.assertEqual(teleop_argv[teleop_argv.index("--effector-driver") + 1], "pkg.mod:MyDriver")
        eff_argv = custom_kind.processes["effector"].argv
        self.assertEqual(eff_argv[eff_argv.index("--effector") + 1], "my_tool")
        self.assertEqual(eff_argv[eff_argv.index("--effector-driver") + 1], "pkg.mod:MyDriver")
        self.assertEqual(eff_argv[eff_argv.index("--effector-remote") + 1], "tcp://127.0.0.1:9999")

        none_cfg = Config.from_env(self.env(EFFECTOR_KIND="none"))
        self.assertEqual(none_cfg.effector_kind, "none")
        self.assertNotIn("effector", none_cfg.processes)
        self.assertIn("--no-effector", none_cfg.processes["teleop"].argv)

        custom_cmd = Config.from_env(
            self.env(EFFECTOR_KIND="gripper", EFFECTOR_CMD="python3 /opt/my_eff.py --foo")
        )
        self.assertEqual(
            custom_cmd.processes["effector"].argv,
            ("python3", "/opt/my_eff.py", "--foo"),
        )

        disabled_cmd = Config.from_env(
            self.env(EFFECTOR_KIND="gripper", EFFECTOR_CMD="")
        )
        self.assertNotIn("effector", disabled_cmd.processes)

        custom_teleop_no_grip = Config.from_env(
            self.env(TELEOP_GRIPPER="1", TELEOP_CMD="python3 /tmp/t.py --no-gripper")
        )
        self.assertEqual(custom_teleop_no_grip.effector_kind, "none")
        self.assertNotIn("effector", custom_teleop_no_grip.processes)

    def test_hand_flag_absent_by_default(self) -> None:
        cfg = Config.from_env(self.env())
        teleop = cfg.processes["teleop"].argv
        self.assertNotIn("--hand", teleop)
        self.assertNotIn("--gripper", teleop)
        self.assertNotIn("effector", cfg.processes)
        self.assertNotIn("gripper_server", cfg.processes)

    def test_gripper_server_local_remote_custom_and_reconfigure(self) -> None:
        from litearm_vr_bridge.config import (
            GRIPPER_SERVER_PROCESS,
            KIND_GRIPPER,
            reconfigure_effector,
        )

        # Without run_gripper_server.sh present, gripper_server is skipped (minimal mock layout).
        no_launcher = Config.from_env(self.env(EFFECTOR_KIND="gripper"))
        self.assertNotIn(GRIPPER_SERVER_PROCESS, no_launcher.processes)

        # Add run_gripper_server.sh -> local gripper endpoint adds managed gripper_server.
        launcher = self.root / "submodules/litearm-vr-follow/run_gripper_server.sh"
        launcher.write_text("#!/usr/bin/env bash\n", encoding="utf-8")
        local_cfg = Config.from_env(
            self.env(
                TELEOP_GRIPPER="1",
                GRIPPER_CAN="can2",
                GRIPPER_CAN_ID="0x09",
                GRIPPER_MOUNT="reverse",
                GRIPPER_CALIB="/tmp/calib.json",
                LITEGRIP_SDK="/opt/litegrip/src",
                LITEGRIP_CALIB="/tmp/env_calib.json",
            )
        )
        srv = local_cfg.processes[GRIPPER_SERVER_PROCESS]
        self.assertEqual(srv.kind, KIND_GRIPPER)
        self.assertEqual(option_value(srv.argv, "--can"), "can2")
        self.assertEqual(option_value(srv.argv, "--host"), "127.0.0.1")
        self.assertEqual(option_value(srv.argv, "--port"), "9003")
        self.assertEqual(option_value(srv.argv, "--can-id"), "0x09")
        self.assertEqual(option_value(srv.argv, "--mount"), "reverse")
        self.assertEqual(option_value(srv.argv, "--calib"), "/tmp/calib.json")
        self.assertEqual(srv.env["LITEGRIP_SDK"], "/opt/litegrip/src")
        self.assertEqual(srv.env["LITEGRIP_CALIB"], "/tmp/env_calib.json")
        self.assertEqual(
            srv.probe_script,
            str(self.root / "submodules/litearm-vr-follow/gripper_server.py"),
        )

        # Remote endpoint is unmanaged.
        remote_cfg = Config.from_env(
            self.env(TELEOP_GRIPPER="1", TELEOP_GRIPPER_REMOTE="192.168.31.9:9005")
        )
        self.assertNotIn(GRIPPER_SERVER_PROCESS, remote_cfg.processes)

        # Blank GRIPPER_SERVER_CMD opts out; custom GRIPPER_SERVER_CMD overrides as KIND_CUSTOM.
        opted_out = Config.from_env(
            self.env(TELEOP_GRIPPER="1", GRIPPER_SERVER_CMD="")
        )
        self.assertNotIn(GRIPPER_SERVER_PROCESS, opted_out.processes)
        custom_cfg = Config.from_env(
            self.env(TELEOP_GRIPPER="1", GRIPPER_SERVER_CMD="python3 /opt/my_grip.py --port 9003")
        )
        self.assertEqual(custom_cfg.processes[GRIPPER_SERVER_PROCESS].kind, KIND_CUSTOM)

        # Non-gripper modes do not include gripper_server.
        self.assertNotIn(
            GRIPPER_SERVER_PROCESS, Config.from_env(self.env(EFFECTOR_KIND="hand")).processes
        )
        self.assertNotIn(
            GRIPPER_SERVER_PROCESS, Config.from_env(self.env(EFFECTOR_KIND="none")).processes
        )

        # Runtime reconfigure_effector adds/removes gripper_server cleanly.
        bare = Config.from_env(self.env(EFFECTOR_KIND="none"))
        self.assertNotIn(GRIPPER_SERVER_PROCESS, bare.processes)
        to_local_grip = reconfigure_effector(bare, kind="gripper", remote="127.0.0.1:9013")
        self.assertIn(GRIPPER_SERVER_PROCESS, to_local_grip.processes)
        self.assertEqual(
            option_value(to_local_grip.processes[GRIPPER_SERVER_PROCESS].argv, "--port"),
            "9013",
        )
        to_remote_grip = reconfigure_effector(
            to_local_grip, kind="gripper", remote="192.168.31.9:9013"
        )
        self.assertNotIn(GRIPPER_SERVER_PROCESS, to_remote_grip.processes)
        to_hand = reconfigure_effector(to_local_grip, kind="hand")
        self.assertNotIn(GRIPPER_SERVER_PROCESS, to_hand.processes)
        to_none = reconfigure_effector(to_local_grip, kind="none")
        self.assertNotIn(GRIPPER_SERVER_PROCESS, to_none.processes)

    # ── 旧的 METAVR_* 变量名（metavr → teleop 改名留下） ────────────────────

    def test_legacy_blank_cmd_still_disables_the_process(self) -> None:
        """**这条是安全用例**：旧写法 `METAVR_CMD=` 的语义是"这个进程我不要"。

        改名之后如果只认新名字，这个键会被静默忽略、回落到默认命令 —— 一个本该
        不托管 teleop 的真机现场会把它拉起来。
        """
        cfg = Config.from_env(self.env(METAVR_CMD=""))
        self.assertNotIn("teleop", cfg.processes)
        self.assertEqual(cfg.legacy_env, ("METAVR_CMD",))

    def test_legacy_blank_arm_host_still_means_sim_only(self) -> None:
        """**同样是安全用例**：旧写法 `METAVR_ARM_HOST=` 的语义是"只跑仿真"。

        忽略掉就默认接真机 —— 那就成了"配置看着是仿真，实际动真臂"。
        """
        cfg = Config.from_env(self.env(METAVR_ARM_HOST=""))
        argv = cfg.processes["teleop"].argv
        self.assertNotIn("--real", argv)
        self.assertFalse(cfg.real_arm)
        self.assertEqual(cfg.legacy_env, ("METAVR_ARM_HOST",))

    def test_legacy_names_are_reported_for_migration(self) -> None:
        cfg = Config.from_env(self.env(METAVR_SIDE="1", METAVR_VIEWER="rviz"))
        self.assertEqual(cfg.legacy_env, ("METAVR_SIDE", "METAVR_VIEWER"))
        argv = cfg.processes["teleop"].argv
        self.assertIn("--side", argv)
        self.assertEqual(argv[argv.index("--viewer") + 1], "rviz")

    def test_legacy_py_maps_to_server_py(self) -> None:
        """`METAVR_PY` 的尾巴也变了：它现在叫 `TELEOP_SERVER_PY`（不是 TELEOP_PY）。"""
        cfg = Config.from_env(self.env(METAVR_PY="/opt/conda/envs/metavr-arm/bin/python"))
        argv = cfg.processes["teleop"].argv
        self.assertEqual(argv[argv.index("--metavr-py") + 1],
                         "/opt/conda/envs/metavr-arm/bin/python")

    def test_new_name_wins_and_is_not_reported_as_legacy(self) -> None:
        """两个都在 = 迁移途中，不该一直告警。"""
        cfg = Config.from_env(self.env(METAVR_SIDE="0", TELEOP_SIDE="1"))
        self.assertIn("--side", cfg.processes["teleop"].argv)
        self.assertEqual(cfg.legacy_env, ())

    def test_clean_config_reports_no_legacy_names(self) -> None:
        self.assertEqual(Config.from_env(self.env()).legacy_env, ())

    def test_with_overrides_does_not_touch_original(self) -> None:
        cfg = Config.from_env(self.env())
        other = cfg.with_overrides(bridge_port=9999, status_hz=None)
        self.assertEqual(other.bridge_port, 9999)
        self.assertEqual(cfg.bridge_port, 8765)

    # ── 会话遥测自动录制（up.sh --record / BRIDGE_RECORD） ───────────────────

    def test_recording_disabled_by_default_keeps_processes_unchanged(self) -> None:
        cfg = Config.from_env(self.env())
        self.assertFalse(cfg.record_telemetry)
        self.assertIsNone(cfg.record_dir)
        self.assertEqual(cfg.teleop_telemetry_tcp, DEFAULT_TELEOP_TELEMETRY_TCP)
        self.assertEqual(cfg.follow_telemetry_tcp, DEFAULT_FOLLOW_TELEMETRY_TCP)
        self.assertFalse(cfg.teleop_telemetry_tcp_explicit)
        self.assertFalse(cfg.follow_telemetry_tcp_explicit)
        self.assertNotIn(RECORDER_PROCESS, cfg.processes)
        self.assertNotIn("--joint-telemetry", cfg.processes["teleop"].argv)
        self.assertNotIn("--joint-tcp", cfg.processes["teleop"].argv)
        self.assertNotIn("--telemetry-tcp", cfg.processes["follow_server"].argv)

    def test_recording_env_parsing_and_telemetry_injection(self) -> None:
        out_dir = self.root / "custom_recs"
        cfg = Config.from_env(
            self.env(
                BRIDGE_RECORD="1",
                BRIDGE_RECORD_DIR=str(out_dir),
                TELEOP_TELEMETRY_TCP="127.0.0.1:19101",
                FOLLOW_TELEMETRY_TCP="127.0.0.1:19102",
            )
        )
        self.assertTrue(cfg.record_telemetry)
        self.assertEqual(cfg.record_dir, out_dir)
        self.assertTrue(cfg.teleop_telemetry_tcp_explicit)
        self.assertTrue(cfg.follow_telemetry_tcp_explicit)
        # 静态 processes 表仍保持原样（录制仅在会话拉起时按次注入）
        self.assertNotIn(RECORDER_PROCESS, cfg.processes)

        t_argv, t_env, t_ep = with_teleop_telemetry(
            cfg.processes["teleop"], cfg.teleop_telemetry_tcp
        )
        self.assertEqual(t_ep, "127.0.0.1:19101")
        self.assertEqual(t_env, {})
        self.assertIn("--joint-telemetry", t_argv)
        self.assertEqual(option_value(t_argv, "--joint-tcp"), "127.0.0.1:19101")

        f_argv, f_env, f_ep = with_follow_telemetry(
            cfg.processes["follow_server"],
            cfg.follow_telemetry_tcp,
            arm_side=cfg.arm_side,
            arm_id=cfg.zenoh_arm_id,
        )
        self.assertEqual(f_ep, "127.0.0.1:19102")
        self.assertEqual(f_env, {})
        self.assertEqual(option_value(f_argv, "--telemetry-tcp"), "127.0.0.1:19102")
        self.assertEqual(option_value(f_argv, "--arm"), "left")
        self.assertEqual(option_value(f_argv, "--arm-id"), "armA")

        rec_path = out_dir / "joints_20261217_120000.jsonl"
        rec_spec = build_recorder_spec(cfg, rec_path, (t_ep, f_ep))
        self.assertIsNotNone(rec_spec)
        assert rec_spec is not None
        self.assertEqual(rec_spec.kind, KIND_RECORDER)
        self.assertIn(TELEOP_RECORDER_SCRIPT, rec_spec.argv[1])
        self.assertIn("record", rec_spec.argv)
        self.assertIn("--no-zenoh", rec_spec.argv)
        self.assertEqual(option_value(rec_spec.argv, "--out"), str(rec_path))
        self.assertIn("127.0.0.1:19101", rec_spec.argv)
        self.assertIn("127.0.0.1:19102", rec_spec.argv)

    def test_custom_upstream_and_preexisting_flags_are_respected(self) -> None:
        pre_teleop = ProcessSpec(
            name="teleop",
            argv=("python3", "run.py", "--joint-tcp", "127.0.0.1:29101"),
            kind=KIND_TELEOP,
        )
        t_argv, _, t_ep = with_teleop_telemetry(pre_teleop, "127.0.0.1:9101")
        self.assertEqual(t_argv, pre_teleop.argv)
        self.assertEqual(t_ep, "127.0.0.1:29101")

        custom_follow = ProcessSpec(
            name="follow_server",
            argv=("python3", "my_follow.py"),
            kind=KIND_CUSTOM,
        )
        f_argv, f_env, f_ep = with_follow_telemetry(custom_follow, "127.0.0.1:9102")
        self.assertEqual(f_argv, custom_follow.argv)
        self.assertEqual(f_env, {"LITEARM_TELEMETRY_TCP": "127.0.0.1:9102"})
        self.assertEqual(f_ep, "127.0.0.1:9102")

    def test_home_pose_tcp_offset_precedence_and_yaml_defaults(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            root = Path(td)
            cfg_dir = root / "submodules/litearm-vr-teleop/teleop/config"
            cfg_dir.mkdir(parents=True)
            (root / "submodules/litearm-vr-teleop/teleop/launch").mkdir(parents=True)
            (root / "submodules/litearm-vr-teleop/teleop/scripts").mkdir(parents=True)
            (cfg_dir / "teleop.yaml").write_text(
                "\n".join(
                    [
                        "sim:",
                        "  q_home: [-1.1, 0.2, 0.0, -1.5, 0.0, 0.0, 0.0]",
                        "  single_q_home: [0.1, -0.3, 0.0, -1.9, 0.0, 0.0, 0.0]",
                        "tuning:",
                        "  tcp_offset: [0.0, 0.0, 0.01]",
                        "effector:",
                        "  gripper_tcp_offset: [0.0, 0.0, 0.15] # cad",
                        "  hand_tcp_offset: [0.0, 0.0, 0.1182]",
                        "",
                    ]
                ),
                encoding="utf-8",
            )
            base_env = {"BRIDGE_ROOT": str(root)}

            # Default reads teleop.yaml for both side and upright mounts.
            side_yaml = Config.from_env(base_env)
            self.assertTrue(side_yaml.teleop_yaml_loaded)
            self.assertEqual(side_yaml.home_key(), "q_home")
            self.assertEqual(
                side_yaml.effective_home_pose(),
                ((-1.1, 0.2, 0.0, -1.5, 0.0, 0.0, 0.0), "yaml"),
            )
            self.assertEqual(
                side_yaml.effective_tcp_offset(), ((0.0, 0.0, 0.01), "yaml")
            )
            self.assertEqual(
                side_yaml.effective_gripper_tcp_offset(), (0.0, 0.0, 0.15)
            )
            self.assertNotIn("--q-home", side_yaml.processes["teleop"].argv)
            self.assertNotIn("--single-q-home", side_yaml.processes["teleop"].argv)

            upright_yaml = Config.from_env(
                base_env, overrides={"machine.mount": "single_upright"}
            )
            self.assertEqual(upright_yaml.home_key(), "single_q_home")
            self.assertEqual(
                upright_yaml.effective_home_pose(),
                ((0.1, -0.3, 0.0, -1.9, 0.0, 0.0, 0.0), "yaml"),
            )

            # TELEOP_Q_HOME routes only to side mounts; TELEOP_SINGLE_Q_HOME routes only to upright mounts.
            side_pose = "[-1.57, 0.6, 0, -1.7, 0, 0, 0]"
            up_pose = "[0.2, -0.4, 0, -1.8, 0, 0.1, 0]"
            side_env = Config.from_env({**base_env, "TELEOP_Q_HOME": side_pose})
            argv = side_env.processes["teleop"].argv
            idx = argv.index("--q-home")
            self.assertEqual(
                list(argv[idx + 1:idx + 8]),
                ["-1.57", "0.6", "0", "-1.7", "0", "0", "0"],
            )
            self.assertNotIn("--single-q-home", argv)
            self.assertEqual(side_env.effective_home_pose()[1], "env")

            # Switching mount to single_upright must NOT inherit side override.
            switched_up = Config.from_env(
                base_env,
                overrides={"machine.mount": "single_upright", "teleop.q_home": side_pose},
            )
            self.assertEqual(switched_up.home_key(), "single_q_home")
            self.assertEqual(
                switched_up.effective_home_pose(),
                ((0.1, -0.3, 0.0, -1.9, 0.0, 0.0, 0.0), "yaml"),
            )
            self.assertNotIn("--q-home", switched_up.processes["teleop"].argv)
            self.assertNotIn("--single-q-home", switched_up.processes["teleop"].argv)

            # Switching mount to single_side must NOT inherit upright override.
            switched_side = Config.from_env(
                base_env,
                overrides={"machine.mount": "single_side", "teleop.single_q_home": up_pose},
            )
            self.assertEqual(switched_side.home_key(), "q_home")
            self.assertEqual(switched_side.effective_home_pose()[1], "yaml")
            self.assertNotIn("--q-home", switched_side.processes["teleop"].argv)
            self.assertNotIn("--single-q-home", switched_side.processes["teleop"].argv)

            upright_ov = Config.from_env(
                base_env,
                overrides={"machine.mount": "single_upright", "teleop.single_q_home": up_pose},
            )
            argv = upright_ov.processes["teleop"].argv
            idx = argv.index("--single-q-home")
            self.assertEqual(
                list(argv[idx + 1:idx + 8]),
                ["0.2", "-0.4", "0", "-1.8", "0", "0.1", "0"],
            )
            self.assertNotIn("--q-home", argv)
            self.assertEqual(upright_ov.effective_home_pose()[1], "override")

            # Invalid TELEOP_Q_HOME / TELEOP_SINGLE_Q_HOME / TELEOP_GRIPPER_TCP_OFFSET fall back safely.
            bad_cfg = Config.from_env(
                {
                    **base_env,
                    "TELEOP_Q_HOME": "1,2,3",
                    "TELEOP_SINGLE_Q_HOME": "bad",
                    "TELEOP_GRIPPER_TCP_OFFSET": "nan,0,0",
                }
            )
            self.assertEqual(bad_cfg.teleop_q_home, "")
            self.assertEqual(bad_cfg.teleop_single_q_home, "")
            self.assertEqual(bad_cfg.gripper_tcp_offset, "")
            self.assertNotIn("--q-home", bad_cfg.processes["teleop"].argv)

            # Gripper TCP offset overrides TELEOP_TCP_OFFSET & yaml ONLY when effector_kind == gripper.
            grip_cfg = Config.from_env(
                {
                    **base_env,
                    "EFFECTOR_KIND": "gripper",
                    "TELEOP_TCP_OFFSET": "0 0 0.05",
                },
                overrides={"effector.gripper_tcp_offset": "[0, 0, 0.1627]"},
            )
            argv = grip_cfg.processes["teleop"].argv
            idx = argv.index("--tcp-offset")
            self.assertEqual(list(argv[idx + 1:idx + 4]), ["0", "0", "0.1627"])
            self.assertEqual(
                grip_cfg.effective_tcp_offset(), ((0.0, 0.0, 0.1627), "override")
            )

            # Does not leak into bare-arm or hand modes.
            bare_cfg = Config.from_env(
                {**base_env, "EFFECTOR_KIND": "none"},
                overrides={"effector.gripper_tcp_offset": "[0, 0, 0.1627]"},
            )
            self.assertNotIn("--tcp-offset", bare_cfg.processes["teleop"].argv)
            self.assertEqual(bare_cfg.effective_tcp_offset(), ((0.0, 0.0, 0.01), "yaml"))

            hand_cfg = Config.from_env(
                {**base_env, "EFFECTOR_KIND": "hand"},
                overrides={"effector.gripper_tcp_offset": "[0, 0, 0.1627]"},
            )
            self.assertNotIn("--tcp-offset", hand_cfg.processes["teleop"].argv)
            self.assertEqual(hand_cfg.effective_tcp_offset(), ((0.0, 0.0, 0.1182), "yaml"))

            # JSON array form accepted in TELEOP_TCP_OFFSET as well.
            json_env = Config.from_env({**base_env, "TELEOP_TCP_OFFSET": "[0, 0, 0.09]"})
            self.assertEqual(json_env.teleop_tcp_offset, (0.0, 0.0, 0.09))


if __name__ == "__main__":
    unittest.main()
