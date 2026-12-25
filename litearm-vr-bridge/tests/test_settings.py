"""配置面（`settings.py`）：取值校验、覆盖层文件、schema 视图。"""

from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path

from litearm_vr_bridge import settings
from litearm_vr_bridge.config import Config


class CoerceTest(unittest.TestCase):
    def test_bool(self) -> None:
        spec = settings.BY_PATH["machine.real"]
        self.assertIs(settings.coerce(spec, True), True)
        self.assertIs(settings.coerce(spec, "false"), False)
        self.assertIs(settings.coerce(spec, "1"), True)
        with self.assertRaises(settings.SettingsError):
            settings.coerce(spec, "maybe")

    def test_int_bounds(self) -> None:
        spec = settings.BY_PATH["bridge.status_hz"]
        self.assertEqual(settings.coerce(spec, "20"), 20)
        with self.assertRaises(settings.SettingsError):
            settings.coerce(spec, "0")
        with self.assertRaises(settings.SettingsError):
            settings.coerce(spec, "999")
        with self.assertRaises(settings.SettingsError):
            settings.coerce(spec, "x")

    def test_enum_is_case_insensitive_and_canonical(self) -> None:
        spec = settings.BY_PATH["bridge.log_level"]
        self.assertEqual(settings.coerce(spec, "debug"), "DEBUG")
        with self.assertRaises(settings.SettingsError):
            settings.coerce(spec, "TRACE")

    def test_text(self) -> None:
        spec = settings.BY_PATH["follow.serial"]
        self.assertEqual(settings.coerce(spec, "/dev/ttyUSB0"), "/dev/ttyUSB0")


class OverridesFileTest(unittest.TestCase):
    def setUp(self) -> None:
        self._tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self._tmp.cleanup)
        self.path = Path(self._tmp.name) / "overrides.json"

    def test_missing_file_is_empty(self) -> None:
        self.assertEqual(settings.load_overrides(self.path), {})

    def test_roundtrip_and_coercion(self) -> None:
        settings.save_overrides(
            self.path,
            {"bridge.log_level": "debug", "machine.real": "false"},
        )
        loaded = settings.load_overrides(self.path)
        self.assertEqual(loaded, {"bridge.log_level": "DEBUG", "machine.real": False})
        payload = json.loads(self.path.read_text(encoding="utf-8"))
        self.assertEqual(payload["bridge.log_level"], "DEBUG")
        self.assertIs(payload["machine.real"], False)

    def test_bad_json_and_unknown_keys_are_skipped(self) -> None:
        self.path.write_text('{"bridge.log_level": "TRACE", "nope.key": 1}', encoding="utf-8")
        self.assertEqual(settings.load_overrides(self.path), {})
        self.path.write_text("not json", encoding="utf-8")
        self.assertEqual(settings.load_overrides(self.path), {})

    def test_locked_keys_are_not_loaded(self) -> None:
        self.path.write_text('{"bridge.zenoh_listen": "x"}', encoding="utf-8")
        self.assertEqual(settings.load_overrides(self.path), {})

    def test_apply_to_env_uses_primary_variable(self) -> None:
        env = settings.apply_overrides_to_env(
            {"LOG_LEVEL": "WARNING"},
            {"bridge.log_level": "DEBUG", "machine.side": True},
        )
        self.assertEqual(env["LOG_LEVEL"], "DEBUG")
        self.assertEqual(env["TELEOP_SIDE"], "1")

    def test_mount_expands_all_four_variables(self) -> None:
        expected = {
            "single_side": ("0", "1", "0", "0"),
            "single_upright": ("0", "0", "1", "0"),
            "dual_side": ("1", "1", "0", "0"),
            "dual_upright": ("1", "1", "1", "1"),
        }
        for mount, values in expected.items():
            with self.subTest(mount=mount):
                # 覆盖层里残留的旧 TELEOP_UPRIGHT 必须被四个变量一起盖掉。
                env = settings.apply_overrides_to_env(
                    {"TELEOP_UPRIGHT": "1"}, {"machine.mount": mount}
                )
                self.assertEqual(
                    (env["TELEOP_DUAL"], env["TELEOP_SIDE"],
                     env["TELEOP_UPRIGHT"], env["TELEOP_DUAL_UPRIGHT"]),
                    values,
                )

    def test_mount_beats_the_legacy_side_key(self) -> None:
        env = settings.apply_overrides_to_env(
            {}, {"machine.side": True, "machine.mount": "dual_upright"}
        )
        self.assertEqual(env["TELEOP_DUAL"], "1")
        self.assertEqual(env["TELEOP_SIDE"], "1")
        self.assertEqual(env["TELEOP_UPRIGHT"], "1")
        self.assertEqual(env["TELEOP_DUAL_UPRIGHT"], "1")

    def test_mount_roundtrips_in_the_overrides_file(self) -> None:
        settings.save_overrides(self.path, {"machine.mount": "dual_side"})
        self.assertEqual(
            settings.load_overrides(self.path), {"machine.mount": "dual_side"}
        )


class SchemaViewTest(unittest.TestCase):
    def test_entries_mark_source_and_pending(self) -> None:
        cfg = Config(log_level="DEBUG", frame_warn_ms=150.0)
        entries = {
            entry["path"]: entry
            for entry in settings.entries(
                cfg,
                file_overrides={"bridge.log_level": "DEBUG", "safety.frame_warn_ms": 120},
                effective={"bridge.log_level": "DEBUG"},
                base_env={"STATUS_HZ": "20"},
                pending_restart=["safety.frame_warn_ms"],
            )
        }
        self.assertEqual(entries["bridge.log_level"]["source"], "override")
        self.assertEqual(entries["bridge.log_level"]["value"], "DEBUG")
        self.assertTrue(entries["safety.frame_warn_ms"]["pending_restart"])
        self.assertEqual(entries["bridge.status_hz"]["source"], "config")
        self.assertEqual(entries["machine.real"]["source"], "default")
        self.assertFalse(entries["bridge.host"]["writable"])
        self.assertIsNotNone(entries["bridge.host"]["locked_why"])

    def test_schema_publishes_mount_and_hides_the_legacy_side(self) -> None:
        entries = {
            entry["path"]: entry
            for entry in settings.entries(Config(), {}, {}, {})
        }
        mount = entries["machine.mount"]
        self.assertEqual(mount["kind"], "enum")
        self.assertEqual(
            mount["values"],
            ["single_side", "single_upright", "dual_side", "dual_upright"],
        )
        self.assertEqual(mount["value"], "single_side")
        self.assertEqual(mount["apply"], "restart")
        self.assertNotIn("machine.side", entries)

    def test_schema_lists_overrides_file(self) -> None:
        result = settings.schema(
            Config(),
            file_overrides={},
            effective={},
            base_env={},
            pending_restart=[],
            overrides_path=Path("/tmp/overrides.json"),
        )
        self.assertIsNone(result["config_file"])
        self.assertEqual(result["overrides_file"], "/tmp/overrides.json")
        self.assertIn("entries", result)


class ConfigOverridesTest(unittest.TestCase):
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
        (self.root / "submodules/litearm-vr-follow/run_status_aggregator.sh").write_text(
            "#!/bin/sh\n", encoding="utf-8"
        )

    def env(self, **over: str) -> dict[str, str]:
        env = {"BRIDGE_ROOT": str(self.root)}
        env.update(over)
        return env

    def test_overrides_path_is_only_loaded_when_asked(self) -> None:
        path = self.root / "overrides.json"
        settings.save_overrides(path, {"machine.real": False})
        # 显式 env、没给路径：不读用户机器上的东西
        cfg = Config.from_env(self.env())
        self.assertTrue(cfg.teleop_real)
        # 显式给路径：读
        cfg = Config.from_env(self.env(), overrides_path=path)
        self.assertFalse(cfg.teleop_real)
        self.assertEqual(cfg.overrides, {"machine.real": False})

    def test_override_machine_real_changes_teleop_argv(self) -> None:
        path = self.root / "overrides.json"
        settings.save_overrides(path, {"machine.real": False})
        cfg = Config.from_env(self.env(), overrides_path=path)
        self.assertNotIn("--real", cfg.processes["teleop"].argv)
        self.assertFalse(cfg.real_arm)

    def test_teleop_real_env(self) -> None:
        self.assertTrue(Config.from_env(self.env()).teleop_real)
        self.assertFalse(Config.from_env(self.env(TELEOP_REAL="0")).teleop_real)
        self.assertFalse(
            Config.from_env(self.env(TELEOP_REAL="0")).processes.get("teleop").argv.count("--real")
        )

    def test_aggregator_is_managed_when_launcher_exists(self) -> None:
        cfg = Config.from_env(self.env())
        self.assertIn("status_aggregator", cfg.processes)
        spec = cfg.processes["status_aggregator"]
        self.assertEqual(spec.kind, "aggregator")
        self.assertIn("--zenoh-mode", spec.argv)
        self.assertEqual(spec.argv[spec.argv.index("--zenoh-mode") + 1], "client")
        self.assertEqual(
            spec.argv[spec.argv.index("--zenoh-connect") + 1],
            "tcp/127.0.0.1:7447",
        )
        self.assertTrue(spec.argv[spec.argv.index("--arm") + 1].startswith("armA="))

    def test_aggregator_follows_bridge_loopback_endpoint(self) -> None:
        cfg = Config.from_env(
            self.env(ZENOH_LISTEN_ENDPOINTS="tcp/0.0.0.0:7448")
        )
        spec = cfg.processes["status_aggregator"]
        self.assertEqual(
            spec.argv[spec.argv.index("--zenoh-connect") + 1],
            "tcp/127.0.0.1:7448",
        )

    def test_aggregator_keeps_the_listen_protocol(self) -> None:
        """监听是 udp/，汇总服务就得连 udp/ —— 拼成 tcp/ 等于连一个没人听的口。"""
        cfg = Config.from_env(
            self.env(ZENOH_LISTEN_ENDPOINTS="udp/0.0.0.0:7448")
        )
        spec = cfg.processes["status_aggregator"]
        self.assertEqual(
            spec.argv[spec.argv.index("--zenoh-connect") + 1],
            "udp/127.0.0.1:7448",
        )

    def test_aggregator_skips_endpoints_it_cannot_turn_into_a_client(self) -> None:
        cfg = Config.from_env(
            self.env(
                ZENOH_LISTEN_ENDPOINTS=(
                    "unixsock-stream/not-a-hostport,tcp/0.0.0.0:7448"
                )
            )
        )
        spec = cfg.processes["status_aggregator"]
        self.assertEqual(
            spec.argv[spec.argv.index("--zenoh-connect") + 1],
            "tcp/127.0.0.1:7448",
        )

    def test_blank_aggregator_command_disables_it(self) -> None:
        cfg = Config.from_env(self.env(STATUS_AGGREGATOR_CMD="  "))
        self.assertNotIn("status_aggregator", cfg.processes)

    def test_side_override_beats_the_upright_alias(self) -> None:
        cfg = Config.from_env(
            self.env(TELEOP_UPRIGHT="1"), overrides={"machine.side": True}
        )
        argv = cfg.processes["teleop"].argv
        self.assertIn("--side", argv)
        self.assertNotIn("--upright", argv)
        self.assertTrue(cfg.teleop_side)

    def test_upright_alias_reports_side_false(self) -> None:
        """`TELEOP_UPRIGHT=1` 是正装：配置面与快照都得说侧装 = false。"""
        cfg = Config.from_env(self.env(TELEOP_UPRIGHT="1"))
        self.assertFalse(cfg.teleop_side)
        entry = next(
            item for item in settings.entries(cfg, {}, {}, cfg.base_env)
            if item["path"] == "machine.mount"
        )
        self.assertEqual(entry["value"], "single_upright")

    def test_gripper_defaults(self) -> None:
        cfg = Config.from_env(self.env(TELEOP_GRIPPER="1"))
        self.assertEqual(cfg.gripper_can, "can0")
        self.assertEqual(cfg.gripper_endpoint, "127.0.0.1:9003")
        cfg = Config.from_env(self.env())
        self.assertEqual(cfg.gripper_can, "")
        # 显式写了 CAN 口 = 这条臂有夹爪（汇总服务要轮询它），与 teleop 开不开无关
        cfg = Config.from_env(self.env(GRIPPER_CAN="can1"))
        self.assertFalse(cfg.teleop_gripper)
        self.assertEqual(cfg.gripper_can, "can1")
        self.assertEqual(cfg.gripper_endpoint, "127.0.0.1:9003")

    def test_home_pose_and_gripper_tcp_offset_schema_and_coerce(self) -> None:
        self.assertNotIn("teleop.home_pose", settings.BY_PATH)
        canonical_home = "[-1.57, 0.6, 0.0, -1.7, 0.0, 0.0, 0.0]"
        canonical_up_home = "[0.1, -0.3, 0.0, -1.9, 0.0, 0.2, 0.0]"
        for path in ("teleop.q_home", "teleop.single_q_home"):
            home_spec = settings.BY_PATH[path]
            self.assertEqual(settings.coerce(home_spec, ""), "")
            self.assertEqual(
                settings.coerce(home_spec, "[-1.57, 0.6, 0, -1.7, -0.0, 0, 0]"),
                canonical_home,
            )
            self.assertEqual(
                settings.coerce(home_spec, "-1.57, 0.6, 0, -1.7, 0, 0, 0"),
                canonical_home,
            )
            self.assertEqual(
                settings.coerce(home_spec, [-1.57, 0.6, 0, -1.7, 0, 0, 0]),
                canonical_home,
            )
            for bad in ("1,2,3", "nan,0,0,0,0,0,0", "inf,0,0,0,0,0,0", "a,b,c,d,e,f,g", [True, 0, 0, 0, 0, 0, 0]):
                with self.subTest(path=path, bad_home=bad):
                    with self.assertRaises(settings.SettingsError):
                        settings.coerce(home_spec, bad)

        tcp_spec = settings.BY_PATH["effector.gripper_tcp_offset"]
        canonical_tcp = "[0.0, 0.0, 0.1627]"
        self.assertEqual(settings.coerce(tcp_spec, ""), "")
        self.assertEqual(settings.coerce(tcp_spec, "[0, 0, 0.1627]"), canonical_tcp)
        self.assertEqual(settings.coerce(tcp_spec, "0, 0, 0.1627"), canonical_tcp)
        self.assertEqual(settings.coerce(tcp_spec, "0 0 0.1627"), canonical_tcp)
        self.assertEqual(settings.coerce(tcp_spec, [0, 0, 0.1627]), canonical_tcp)
        for bad in ("0,0", "0,0,nan", "0,0,inf", "0,0,abc", [0, 0, False], {"x": 0}):
            with self.subTest(bad_tcp=bad):
                with self.assertRaises(settings.SettingsError):
                    settings.coerce(tcp_spec, bad)

        entries = {
            entry["path"]: entry
            for entry in settings.entries(Config(), {}, {}, {})
        }
        self.assertNotIn("teleop.home_pose", entries)
        for path in ("teleop.q_home", "teleop.single_q_home"):
            self.assertEqual(entries[path]["kind"], "text")
            self.assertEqual(entries[path]["apply"], "live")
            self.assertEqual(entries[path]["value"], "")
        self.assertEqual(entries["effector.gripper_tcp_offset"]["kind"], "text")
        self.assertEqual(entries["effector.gripper_tcp_offset"]["apply"], "live")
        self.assertEqual(entries["effector.gripper_tcp_offset"]["value"], "")

        env = settings.apply_overrides_to_env(
            {},
            {
                "teleop.q_home": canonical_home,
                "teleop.single_q_home": canonical_up_home,
                "effector.gripper_tcp_offset": canonical_tcp,
            },
        )
        self.assertEqual(env["TELEOP_Q_HOME"], canonical_home)
        self.assertEqual(env["TELEOP_SINGLE_Q_HOME"], canonical_up_home)
        self.assertEqual(env["TELEOP_GRIPPER_TCP_OFFSET"], canonical_tcp)

        with tempfile.TemporaryDirectory() as td:
            path = Path(td) / "overrides.json"
            settings.save_overrides(
                path,
                {
                    "teleop.q_home": [-1.57, 0.6, 0, -1.7, 0, 0, 0],
                    "teleop.single_q_home": [0.1, -0.3, 0, -1.9, 0, 0.2, 0],
                    "effector.gripper_tcp_offset": [0, 0, 0.1627],
                },
            )
            self.assertEqual(
                settings.load_overrides(path),
                {
                    "teleop.q_home": canonical_home,
                    "teleop.single_q_home": canonical_up_home,
                    "effector.gripper_tcp_offset": canonical_tcp,
                },
            )


if __name__ == "__main__":
    unittest.main()
