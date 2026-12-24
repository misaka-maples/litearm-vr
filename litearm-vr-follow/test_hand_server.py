#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Unit tests for `linkerbot_adapter.py`, `hand_server.py`, and vendored Linkerbot SDKs.

Pure Python stdlib (no hardware, no CAN, no `python-can` required at test time).
Usage: python3 test_hand_server.py
"""
from __future__ import annotations

import hashlib
import json
import os
import pathlib
import socket
import subprocess
import sys
import tempfile
import threading
import time
import types
import unittest
from unittest import mock

HERE = pathlib.Path(__file__).resolve().parent
VENDOR = HERE / "vendor"
TREE_HASH_HAND = "e27ee786a149fa6d30a4d56ce2b801ba28530079718bd6086d3557849090264d"
TREE_HASH_TRANSPORT = "af7c7a84b1a64bd034b5e63379310c7fb5d0ca8816cf2afafc9e7a405e745e56"

sys.path.insert(0, str(HERE))
import follow_config  # noqa: E402
import hand_server  # noqa: E402
import linkerbot_adapter  # noqa: E402


def _tree_hash(root: pathlib.Path) -> str:
    h = hashlib.sha256()
    for p in sorted(root.rglob("*")):
        if not p.is_file() or "__pycache__" in p.parts or p.name == "VENDORED.md":
            continue
        h.update((p.relative_to(root).as_posix() + "\n").encode())
        h.update(p.read_bytes())
    return h.hexdigest()


class _FakeHandle:
    def __init__(self, record: dict, kind: str, payload: object = None) -> None:
        self._record = record
        self._kind = kind
        self._payload = payload

    def wait(self, timeout: float | None = None) -> None:
        self._record["waits"].append((self._kind, timeout, self._payload))


class _FakeTransport:
    def __init__(self, kind: str, channel: str) -> None:
        self.kind = kind
        self.channel = channel


class _FakeTransportKind:
    CAN = types.SimpleNamespace(value="can")
    CAN_FD = types.SimpleNamespace(value="can_fd")


class _FakeDeviceConfig:
    def __init__(self, **kwargs: object) -> None:
        self.kwargs = dict(kwargs)


class _FakeDiscoveryConfig:
    def __init__(self, **kwargs: object) -> None:
        self.kwargs = dict(kwargs)


class _FakeHandDevice:
    def __init__(
        self,
        *,
        model: str,
        side: str | None = None,
        transport: object = None,
        protocol: str | None = None,
        config: object = None,
        fail_on_call: int | None = None,
        log: list[dict] | None = None,
    ) -> None:
        self.model = model
        self.side = side
        self.transport = transport
        self.protocol = protocol
        self.config = config
        self.fail_on_call = fail_on_call
        self.calls = 0
        self.record: dict = {
            "model": model,
            "side": side,
            "transport": transport,
            "protocol": protocol,
            "config": config,
            "opened": 0,
            "enabled": 0,
            "closed": 0,
            "angles": [],
            "waits": [],
        }
        if log is not None:
            log.append(self.record)

    def open(self) -> "_FakeHandDevice":
        self.record["opened"] += 1
        return self

    def enable(self) -> _FakeHandle:
        self.record["enabled"] += 1
        return _FakeHandle(self.record, "enable")

    def set_percent_angles(self, values: object) -> _FakeHandle:
        self.calls += 1
        if self.fail_on_call is not None and self.calls == self.fail_on_call:
            raise RuntimeError("simulated bus error")
        vals = tuple(values)  # type: ignore[arg-type]
        self.record["angles"].append(vals)
        return _FakeHandle(self.record, "angles", vals)

    def close(self) -> None:
        self.record["closed"] += 1


class _FakeCandidate:
    def __init__(
        self,
        model: str,
        side: str | None,
        *,
        reported_side: str | None = None,
        log: list[dict] | None = None,
    ) -> None:
        self.identity = types.SimpleNamespace(
            model=model,
            side=None if side is None else types.SimpleNamespace(value=side),
        )
        self.reported_side = (
            None
            if reported_side is None
            else types.SimpleNamespace(value=reported_side)
        )
        self._model = model
        self._side = side
        self._log = log

    def create_hand_device(self) -> _FakeHandDevice:
        return _FakeHandDevice(
            model=self._model,
            side=None if self._model == "L30" else self._side,
            transport=_FakeTransport("discovered", "can0"),
            protocol="discovered",
            log=self._log,
        )


def _make_fake_sdk(
    *,
    candidates: tuple[object, ...] = (),
    failures: tuple[object, ...] = (),
    fail_first_device_call: int | None = None,
) -> tuple[linkerbot_adapter.SdkBundle, list[dict], list[dict]]:
    created: list[dict] = []
    discoveries: list[dict] = []
    device_counter = {"n": 0}

    def _device_factory(**kwargs: object) -> _FakeHandDevice:
        device_counter["n"] += 1
        fail_on = (
            fail_first_device_call if device_counter["n"] == 1 else None
        )
        return _FakeHandDevice(
            model=str(kwargs["model"]),
            side=kwargs.get("side"),  # type: ignore[arg-type]
            transport=kwargs.get("transport"),
            protocol=kwargs.get("protocol"),  # type: ignore[arg-type]
            config=kwargs.get("config"),
            fail_on_call=fail_on,
            log=created,
        )

    def _discover(cfg: _FakeDiscoveryConfig) -> object:
        discoveries.append(dict(cfg.kwargs))
        return types.SimpleNamespace(
            verified_candidates=candidates,
            failures=failures,
        )

    sdk = linkerbot_adapter.SdkBundle(
        hand_module=types.SimpleNamespace(),
        HandDevice=_device_factory,
        DeviceConfig=_FakeDeviceConfig,
        TransportKind=_FakeTransportKind,
        discover_hands=_discover,
        DiscoveryConfig=_FakeDiscoveryConfig,
        CANTransport=lambda ch: _FakeTransport("can", ch),
        SocketCANFDTransport=lambda ch: _FakeTransport("can_fd", ch),
        get_declared_capabilities=lambda *a, **kw: None,
    )
    return sdk, created, discoveries


class VendoredSdkTests(unittest.TestCase):
    def test_vendored_tree_hashes_match(self) -> None:
        self.assertEqual(_tree_hash(VENDOR / "linkerbot_hand"), TREE_HASH_HAND)
        self.assertEqual(_tree_hash(VENDOR / "linkerbot_transport"), TREE_HASH_TRANSPORT)

    def test_sdk_source_dirs_priority_and_fallbacks(self) -> None:
        self.assertEqual(linkerbot_adapter.sdk_source_dirs({}), [str(VENDOR)])
        self.assertEqual(
            linkerbot_adapter.sdk_source_dirs({"LINKERBOT_SDK": "/nonexistent/sdk"}),
            [str(VENDOR)],
        )
        with tempfile.TemporaryDirectory() as tmp:
            # Direct <dir>/linkerbot_hand layout without linkerbot_transport appends vendor.
            direct = pathlib.Path(tmp) / "direct"
            (direct / "linkerbot_hand").mkdir(parents=True)
            (direct / "linkerbot_hand" / "__init__.py").write_text("", encoding="utf-8")
            self.assertEqual(
                linkerbot_adapter.sdk_source_dirs({"LINKERBOT_SDK": str(direct)}),
                [str(direct), str(VENDOR)],
            )

            # <dir>/src/linkerbot_hand layout with its own linkerbot_transport wins alone.
            repo = pathlib.Path(tmp) / "repo"
            for pkg in ("linkerbot_hand", "linkerbot_transport"):
                (repo / "src" / pkg).mkdir(parents=True)
                (repo / "src" / pkg / "__init__.py").write_text("", encoding="utf-8")
            self.assertEqual(
                linkerbot_adapter.sdk_source_dirs({"LINKERBOT_SDK": str(repo)}),
                [str(repo / "src")],
            )

    def test_clean_subprocess_import_and_all_8_model_specs_match_sdk(self) -> None:
        env = dict(os.environ)
        env.pop("LINKERBOT_SDK", None)
        specs_payload = {
            m: {
                "joint_names": list(s.joint_names),
                "open": list(s.open_percent),
                "stage1": list(s.close_stage1_percent),
                "close": list(s.close_percent),
                "side_required": s.side_required,
                "requires_enable": s.requires_enable,
                "default_protocol": s.default_protocol,
                "default_transport": s.default_transport,
            }
            for m, s in linkerbot_adapter.MODEL_SPECS.items()
        }
        code = (
            "import json, os, sys, types\n"
            "try:\n"
            "    import can\n"
            "except ModuleNotFoundError:\n"
            "    fc = types.ModuleType('can')\n"
            "    fc.BitTimingFd = type('BitTimingFd', (), {})\n"
            "    fc.Message = type('Message', (), {})\n"
            "    fc.BusABC = type('BusABC', (), {})\n"
            "    fc.CanError = Exception\n"
            "    sys.modules['can'] = fc\n"
            "import linkerbot_adapter\n"
            "sdk = linkerbot_adapter.load_sdk()\n"
            "import linkerbot_hand, linkerbot_transport\n"
            "assert os.path.realpath(linkerbot_hand.__file__).startswith("
            "    os.path.realpath('vendor/linkerbot_hand') + os.sep)\n"
            "assert os.path.realpath(linkerbot_transport.__file__).startswith("
            "    os.path.realpath('vendor/linkerbot_transport') + os.sep)\n"
            "from linkerbot_hand.capabilities.registry import SUPPORTED_MODELS, get_declared_capabilities\n"
            "assert tuple(SUPPORTED_MODELS) == linkerbot_adapter.SUPPORTED_MODELS\n"
            "specs = json.loads(sys.argv[1])\n"
            "for m in SUPPORTED_MODELS:\n"
            "    s = specs[m]\n"
            "    cap = get_declared_capabilities(m, side=None if m == 'L30' else 'right')\n"
            "    assert list(cap.joint_names) == s['joint_names'], (m, cap.joint_names, s['joint_names'])\n"
            "    assert cap.protocol.value == s['default_protocol'], m\n"
            "    assert cap.transport.kind.value == s['default_transport'], m\n"
            "    assert cap.operations.enable == s['requires_enable'], m\n"
            "    n = len(cap.joint_names)\n"
            "    for k in ('open', 'stage1', 'close'):\n"
            "        assert len(s[k]) == n, (m, k)\n"
            "        assert all(0.0 <= v <= 100.0 for v in s[k]), (m, k, s[k])\n"
            "print('OK')\n"
        )
        proc = subprocess.run(
            [sys.executable, "-c", code, json.dumps(specs_payload)],
            cwd=str(HERE),
            env=env,
            capture_output=True,
            text=True,
        )
        self.assertEqual(proc.returncode, 0, msg=proc.stderr or proc.stdout)
        self.assertEqual(proc.stdout.strip(), "OK")

    def test_load_sdk_actionable_errors(self) -> None:
        real_import = __import__

        def _fail_can(name: str, *args: object, **kwargs: object) -> object:
            if name == "can" or name == "linkerbot_hand":
                raise ModuleNotFoundError("No module named 'can'", name="can")
            return real_import(name, *args, **kwargs)

        with mock.patch("builtins.__import__", side_effect=_fail_can):
            with self.assertRaises(linkerbot_adapter.LinkerbotSdkError) as ctx:
                linkerbot_adapter.load_sdk({})
        self.assertIn("python-can", str(ctx.exception))

        def _fail_hand(name: str, *args: object, **kwargs: object) -> object:
            if name == "linkerbot_hand":
                raise ModuleNotFoundError("No module named 'linkerbot_hand'", name="linkerbot_hand")
            return real_import(name, *args, **kwargs)

        with mock.patch("builtins.__import__", side_effect=_fail_hand):
            with self.assertRaises(linkerbot_adapter.LinkerbotSdkError) as ctx2:
                linkerbot_adapter.load_sdk({})
        self.assertIn("LINKERBOT_SDK", str(ctx2.exception))
        self.assertIn("pip install linkerbot-hand", str(ctx2.exception))


class AdapterTests(unittest.TestCase):
    def test_all_8_models_explicit_mode(self) -> None:
        for model in linkerbot_adapter.SUPPORTED_MODELS:
            with self.subTest(model=model):
                sdk, created, _ = _make_fake_sdk()
                sleeps: list[float] = []
                spec = linkerbot_adapter.MODEL_SPECS[model]
                hop_id = 1 if spec.requires_hop_request_id else None
                adapter = linkerbot_adapter.LinkerbotHandAdapter(
                    can="can7",
                    model=model,
                    hop_request_id=hop_id,
                    thumb_delay_s=0.25,
                    command_timeout_s=1.5,
                    sdk=sdk,
                    sleep_fn=sleeps.append,
                )
                self.assertEqual(adapter.execute("right", "close"), model)
                self.assertEqual(adapter.execute("right", "open"), model)
                self.assertEqual(len(created), 1)
                rec = created[0]
                self.assertEqual(rec["model"], model)
                self.assertEqual(rec["side"], None if model == "L30" else "right")
                self.assertEqual(rec["transport"].kind, spec.default_transport)
                self.assertEqual(rec["transport"].channel, "can7")
                self.assertEqual(rec["protocol"], spec.default_protocol)
                self.assertEqual(rec["opened"], 1)
                self.assertEqual(rec["enabled"], 1 if model == "L30" else 0)
                self.assertEqual(
                    rec["angles"],
                    [spec.close_stage1_percent, spec.close_percent, spec.open_percent],
                )
                self.assertEqual(sleeps, [0.25])
                adapter.close()
                self.assertEqual(rec["closed"], 1)

    def test_hop_transport_overrides_and_o30_request_id_sync(self) -> None:
        # L6 with can_fd and protocol=auto selects HOP + SocketCANFDTransport.
        sdk, created, _ = _make_fake_sdk()
        adapter = linkerbot_adapter.LinkerbotHandAdapter(
            can="can0", model="l6", transport="can_fd", sdk=sdk
        )
        adapter.execute("left", "open")
        self.assertEqual(created[0]["protocol"], "hop")
        self.assertEqual(created[0]["transport"].kind, "can_fd")
        self.assertEqual(created[0]["config"].kwargs["hop_transport"].value, "can_fd")

        # L6 explicit HOP over classic CAN.
        sdk2, created2, _ = _make_fake_sdk()
        adapter2 = linkerbot_adapter.LinkerbotHandAdapter(
            can="can0", model="L6", transport="can", protocol="hop", hop_request_id=3, sdk=sdk2
        )
        adapter2.execute("left", "open")
        self.assertEqual(created2[0]["transport"].kind, "can")
        self.assertEqual(created2[0]["config"].kwargs["hop_transport"].value, "can")
        self.assertEqual(created2[0]["config"].kwargs["hop_request_id"], 3)

        # O30 over classic CAN syncs o30_request_id with hop_request_id.
        sdk3, created3, _ = _make_fake_sdk()
        adapter3 = linkerbot_adapter.LinkerbotHandAdapter(
            can="can1", model="O30", transport="can", hop_request_id=2, sdk=sdk3
        )
        adapter3.execute("right", "open")
        self.assertEqual(created3[0]["transport"].kind, "can")
        self.assertEqual(created3[0]["config"].kwargs["hop_request_id"], 2)
        self.assertEqual(created3[0]["config"].kwargs["o30_request_id"], 2)

    def test_auto_discovery_variants_and_errors(self) -> None:
        # Single right hand.
        log: list[dict] = []
        sdk, _c, disc = _make_fake_sdk(candidates=(_FakeCandidate("O6", "right", log=log),))
        adapter = linkerbot_adapter.LinkerbotHandAdapter(can="can2", model="auto", sdk=sdk, sleep_fn=lambda _: None)
        self.assertEqual(adapter.execute("right", "open"), "O6")
        self.assertEqual(disc[0]["channels"], ("can2",))
        self.assertEqual(disc[0]["backends"], ("socketcan",))
        self.assertEqual(adapter.connected_models(), {"right": "O6"})

        # Wrong side raises clearly.
        with self.assertRaises(RuntimeError) as ctx_side:
            adapter.execute("left", "open")
        self.assertIn("O6(right)", str(ctx_side.exception))

        # Dual hands on one bus.
        dual_log: list[dict] = []
        sdk_dual, _, _ = _make_fake_sdk(
            candidates=(
                _FakeCandidate("L6", "left", log=dual_log),
                _FakeCandidate("L20", "right", log=dual_log),
            )
        )
        adapter_dual = linkerbot_adapter.LinkerbotHandAdapter(model="auto", sdk=sdk_dual, sleep_fn=lambda _: None)
        self.assertEqual(adapter_dual.execute("left", "open"), "L6")
        self.assertEqual(adapter_dual.execute("right", "open"), "L20")
        self.assertEqual(adapter_dual.connected_models(), {"left": "L6", "right": "L20"})

        # L30 side-independent discovery calls enable().
        l30_log: list[dict] = []
        sdk_l30, _, _ = _make_fake_sdk(
            candidates=(_FakeCandidate("L30", "not_applicable", reported_side=None, log=l30_log),)
        )
        adapter_l30 = linkerbot_adapter.LinkerbotHandAdapter(model="auto", sdk=sdk_l30, sleep_fn=lambda _: None)
        self.assertEqual(adapter_l30.execute("left", "open"), "L30")
        self.assertEqual(l30_log[0]["enabled"], 1)
        self.assertIsNone(l30_log[0]["side"])

        # No hand found.
        sdk_empty, _, _ = _make_fake_sdk(candidates=(), failures=(types.SimpleNamespace(message="bus down"),))
        adapter_empty = linkerbot_adapter.LinkerbotHandAdapter(model="auto", sdk=sdk_empty)
        with self.assertRaises(RuntimeError) as ctx_empty:
            adapter_empty.execute("left", "open")
        self.assertIn("bus down", str(ctx_empty.exception))

        # Ambiguous candidates.
        sdk_amb, _, _ = _make_fake_sdk(
            candidates=(_FakeCandidate("L6", "left"), _FakeCandidate("O6", "left"))
        )
        adapter_amb = linkerbot_adapter.LinkerbotHandAdapter(model="auto", sdk=sdk_amb)
        with self.assertRaises(RuntimeError) as ctx_amb:
            adapter_amb.execute("left", "open")
        self.assertIn("Ambiguous", str(ctx_amb.exception))

    def test_validation_and_reconnect_on_error(self) -> None:
        sdk, _, _ = _make_fake_sdk()
        with self.assertRaises(ValueError) as ctx:
            linkerbot_adapter.LinkerbotHandAdapter(model="NO_SUCH_HAND", sdk=sdk)
        for m in linkerbot_adapter.SUPPORTED_MODELS:
            self.assertIn(m, str(ctx.exception))

        with self.assertRaises(ValueError):
            linkerbot_adapter.LinkerbotHandAdapter(model="A30", sdk=sdk)
        with self.assertRaises(ValueError):
            linkerbot_adapter.LinkerbotHandAdapter(model="L20", transport="can_fd", sdk=sdk)
        with self.assertRaises(ValueError):
            linkerbot_adapter.LinkerbotHandAdapter(model="O20", transport="can", sdk=sdk)
        with self.assertRaises(ValueError):
            linkerbot_adapter.LinkerbotHandAdapter(model="L6", protocol="l30_z", sdk=sdk)
        with self.assertRaises(ValueError):
            linkerbot_adapter.LinkerbotHandAdapter(model="L6", thumb_delay_s=-0.1, sdk=sdk)
        with self.assertRaises(ValueError):
            linkerbot_adapter.LinkerbotHandAdapter(model="L6", command_timeout_s=0.0, sdk=sdk)
        with self.assertRaises(ValueError):
            linkerbot_adapter.LinkerbotHandAdapter(model="L6", hop_request_id=0x400, sdk=sdk)

        # Failed command evicts and closes broken device; next command opens a fresh one.
        sdk_rec, created_rec, _ = _make_fake_sdk(fail_first_device_call=1)
        adapter = linkerbot_adapter.LinkerbotHandAdapter(model="L6", sdk=sdk_rec, sleep_fn=lambda _: None)
        with self.assertRaises(RuntimeError):
            adapter.execute("left", "open")
        self.assertEqual(created_rec[0]["closed"], 1)
        self.assertEqual(adapter.execute("left", "open"), "L6")
        self.assertEqual(len(created_rec), 2)
        adapter.close()
        self.assertEqual(created_rec[1]["closed"], 1)


class _RecordingAdapter:
    def __init__(self) -> None:
        self.can = "can0"
        self.model = "auto"
        self.events: list[tuple[str, str]] = []
        self.closed = False
        self._lock = threading.Lock()
        self._in_flight = 0
        self.max_in_flight = 0
        self.done = threading.Event()
        self.expected = 0

    def execute(self, side: str, action: str) -> str:
        with self._lock:
            self._in_flight += 1
            self.max_in_flight = max(self.max_in_flight, self._in_flight)
        try:
            time.sleep(0.01)
            with self._lock:
                self.events.append((side, action))
                if self.expected and len(self.events) >= self.expected:
                    self.done.set()
            return "L6"
        finally:
            with self._lock:
                self._in_flight -= 1

    def connected_models(self) -> dict[str, str]:
        return {"left": "L6"}

    def close(self) -> None:
        self.closed = True


class ServerAndConfigTests(unittest.TestCase):
    def test_queue_serializes_fifo_and_shutdown_closes(self) -> None:
        rec = _RecordingAdapter()
        rec.expected = 4
        ctrl = hand_server.HandCanControl(adapter=rec)
        ctrl.close("left")
        ctrl.open("right")
        ctrl.open("left")
        ctrl.close("right")
        self.assertTrue(rec.done.wait(timeout=3.0))
        self.assertEqual(rec.max_in_flight, 1)
        self.assertEqual(
            rec.events,
            [("left", "close"), ("right", "open"), ("left", "open"), ("right", "close")],
        )
        ctrl.shutdown()
        self.assertTrue(rec.closed)

    def test_tcp_json_protocol(self) -> None:
        rec = _RecordingAdapter()
        rec.expected = 2
        srv = hand_server.HandServer(adapter=rec)
        sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        sock.bind(("127.0.0.1", 0))
        sock.listen(4)
        port = int(sock.getsockname()[1])
        stop = threading.Event()

        def _accept_once() -> None:
            sock.settimeout(0.2)
            while not stop.is_set():
                try:
                    conn, addr = sock.accept()
                except socket.timeout:
                    continue
                except OSError:
                    break
                srv._serve_conn(conn, addr)
                break

        th = threading.Thread(target=_accept_once, daemon=True)
        th.start()
        try:
            with socket.create_connection(("127.0.0.1", port), timeout=2.0) as cli:
                f = cli.makefile("rwb")
                def _rpc(raw: bytes) -> dict:
                    f.write(raw + b"\n")
                    f.flush()
                    return json.loads(f.readline().decode("utf-8"))

                ping = _rpc(b'{"cmd":"ping"}')
                self.assertEqual(ping["ok"], True)
                self.assertEqual(ping["cmd"], "ping")
                self.assertEqual(ping["can"], "can0")
                self.assertEqual(ping["model"], "auto")
                self.assertEqual(ping["connected"], {"left": "L6"})

                self.assertEqual(
                    _rpc(b'{"cmd":"close","side":"left"}'),
                    {"ok": True, "cmd": "close", "side": "left"},
                )
                self.assertEqual(
                    _rpc(b'{"cmd":"open","side":"right"}'),
                    {"ok": True, "cmd": "open", "side": "right"},
                )
                self.assertFalse(_rpc(b'{"cmd":"close","side":"middle"}')["ok"])
                self.assertFalse(_rpc(b'{"cmd":"dance"}')["ok"])
                self.assertFalse(_rpc(b"{bad json")["ok"])
                self.assertFalse(_rpc(b'["not","an","object"]')["ok"])
        finally:
            stop.set()
            sock.close()
            th.join(timeout=2.0)
            self.assertTrue(rec.done.wait(timeout=3.0))
            srv.shutdown()
        self.assertEqual(rec.events, [("left", "close"), ("right", "open")])
        self.assertTrue(rec.closed)

    def test_follow_config_hand_schema_matches_parser(self) -> None:
        cfg = follow_config.load()
        hand_cfg = cfg["hand"]
        argv = follow_config.build_argv("hand", hand_cfg, [])
        parsed = hand_server.build_parser().parse_args(argv)
        self.assertEqual(parsed.can, hand_cfg["can"])
        self.assertEqual(parsed.model, hand_cfg["model"])
        self.assertEqual(parsed.transport, hand_cfg["transport"])
        self.assertEqual(parsed.protocol, hand_cfg["protocol"])
        self.assertEqual(parsed.thumb_delay, hand_cfg["thumb_delay"])
        self.assertEqual(parsed.command_timeout, hand_cfg["command_timeout"])
        self.assertEqual(parsed.port, hand_cfg["port"])

        # CLI override wins and hex hop_request_id parses cleanly.
        argv_hex = follow_config.build_argv(
            "hand",
            dict(hand_cfg, model="A30", hop_request_id="0x05"),
            ["--port", "9104"],
        ) + ["--port", "9104"]
        parsed_hex = hand_server.build_parser().parse_args(argv_hex)
        self.assertEqual(parsed_hex.model, "A30")
        self.assertEqual(parsed_hex.hop_request_id, 5)
        self.assertEqual(parsed_hex.port, 9104)


def main() -> int:
    suite = unittest.defaultTestLoader.loadTestsFromModule(sys.modules[__name__])
    result = unittest.TextTestRunner(verbosity=2).run(suite)
    return 0 if result.wasSuccessful() else 1


if __name__ == "__main__":
    sys.exit(main())
