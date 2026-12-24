#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Model-agnostic adapter between `hand_server.py` and `linkerbot_hand` v1.2.x.

This module uses only the Python standard library at import time so that
`hand_server.py` and CI unit tests can import without `python-can` installed.
The vendored (or overridden) `linkerbot_hand` and `linkerbot_transport`
packages are loaded lazily via `load_sdk()`.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
import os
import sys
import threading
import time
from typing import Any, Callable, Mapping

__all__ = [
    "LinkerbotHandAdapter",
    "LinkerbotSdkError",
    "MODEL_ALIASES",
    "MODEL_SPECS",
    "ModelSpec",
    "SUPPORTED_MODELS",
    "SdkBundle",
    "load_sdk",
    "normalize_model",
    "sdk_source_dirs",
]

_HERE = os.path.dirname(os.path.abspath(__file__))
_VENDOR_DIR = os.path.join(_HERE, "vendor")

SUPPORTED_MODELS: tuple[str, ...] = (
    "L6",
    "O6",
    "L20Lite",
    "L20",
    "O20",
    "L30",
    "O30",
    "A30",
)

MODEL_ALIASES: dict[str, str] = {
    "l6": "L6",
    "o6": "O6",
    "l20lite": "L20Lite",
    "l20-lite": "L20Lite",
    "l20_lite": "L20Lite",
    "l20": "L20",
    "o20": "O20",
    "l30": "L30",
    "o30": "O30",
    "a30": "A30",
}

VALID_TRANSPORTS: tuple[str, ...] = ("auto", "can", "can_fd")
VALID_PROTOCOLS: tuple[str, ...] = ("auto", "legacy", "hop", "l30_z")
MAX_HOP_REQUEST_ID = 0x3FE


class LinkerbotSdkError(RuntimeError):
    """Raised when `linkerbot_hand`, `linkerbot_transport`, or `python-can` is unavailable."""


@dataclass(frozen=True)
class ModelSpec:
    """Verified capability metadata and 0..100 percent presets for one model."""

    model: str
    default_protocol: str
    supported_protocols: tuple[str, ...]
    default_transport: str
    supported_transports: tuple[str, ...]
    side_required: bool
    requires_enable: bool
    requires_hop_request_id: bool
    joint_names: tuple[str, ...]
    open_percent: tuple[float, ...]
    close_stage1_percent: tuple[float, ...]
    close_percent: tuple[float, ...]


# Presets strictly follow `linkerbot_hand` v1.2.0 `PercentMapping` definitions:
# - Flexion joints map 0=flexed, 100=extended across L6/O6/L20Lite/L20/O20/L30/O30/A30.
# - Thumb roll/rotation polarity differs between L20/L20Lite and O20/O30.
# - L30 requires side=None, explicit enable(), and joint[16] wrist neutral at 50.0%.
MODEL_SPECS: dict[str, ModelSpec] = {
    "L6": ModelSpec(
        model="L6",
        default_protocol="legacy",
        supported_protocols=("legacy", "hop"),
        default_transport="can",
        supported_transports=("can", "can_fd"),
        side_required=True,
        requires_enable=False,
        requires_hop_request_id=False,
        joint_names=("thumb_flex", "thumb_abd", "index", "middle", "ring", "pinky"),
        open_percent=(100.0, 100.0, 100.0, 100.0, 100.0, 100.0),
        close_stage1_percent=(100.0, 100.0, 0.0, 0.0, 0.0, 0.0),
        close_percent=(0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
    ),
    "O6": ModelSpec(
        model="O6",
        default_protocol="legacy",
        supported_protocols=("legacy", "hop"),
        default_transport="can",
        supported_transports=("can", "can_fd"),
        side_required=True,
        requires_enable=False,
        requires_hop_request_id=False,
        joint_names=("thumb_flex", "thumb_abd", "index", "middle", "ring", "pinky"),
        open_percent=(100.0, 100.0, 100.0, 100.0, 100.0, 100.0),
        close_stage1_percent=(100.0, 100.0, 0.0, 0.0, 0.0, 0.0),
        close_percent=(0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
    ),
    "L20Lite": ModelSpec(
        model="L20Lite",
        default_protocol="legacy",
        supported_protocols=("legacy",),
        default_transport="can",
        supported_transports=("can",),
        side_required=True,
        requires_enable=False,
        requires_hop_request_id=False,
        joint_names=(
            "thumb_flex",
            "thumb_roll",
            "index_flex",
            "middle_flex",
            "ring_flex",
            "pinky_flex",
            "index_abd",
            "ring_abd",
            "pinky_abd",
            "thumb_rotation",
        ),
        open_percent=(100.0, 100.0, 100.0, 100.0, 100.0, 100.0, 50.0, 50.0, 50.0, 100.0),
        close_stage1_percent=(100.0, 100.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 100.0),
        close_percent=(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
    ),
    "L20": ModelSpec(
        model="L20",
        default_protocol="legacy",
        supported_protocols=("legacy",),
        default_transport="can",
        supported_transports=("can",),
        side_required=True,
        requires_enable=False,
        requires_hop_request_id=False,
        joint_names=(
            "thumb_rotation",
            "thumb_roll",
            "thumb_root",
            "thumb_tip",
            "index_abd",
            "index_root",
            "index_tip",
            "middle_abd",
            "middle_root",
            "middle_tip",
            "ring_abd",
            "ring_root",
            "ring_tip",
            "pinky_abd",
            "pinky_root",
            "pinky_tip",
        ),
        open_percent=(
            100.0, 100.0, 100.0, 100.0,
            50.0, 100.0, 100.0,
            50.0, 100.0, 100.0,
            50.0, 100.0, 100.0,
            50.0, 100.0, 100.0,
        ),
        close_stage1_percent=(
            100.0, 100.0, 100.0, 100.0,
            50.0, 0.0, 0.0,
            50.0, 0.0, 0.0,
            50.0, 0.0, 0.0,
            50.0, 0.0, 0.0,
        ),
        close_percent=(
            0.0, 0.0, 0.0, 0.0,
            50.0, 0.0, 0.0,
            50.0, 0.0, 0.0,
            50.0, 0.0, 0.0,
            50.0, 0.0, 0.0,
        ),
    ),
    "O20": ModelSpec(
        model="O20",
        default_protocol="legacy",
        supported_protocols=("legacy",),
        default_transport="can_fd",
        supported_transports=("can_fd",),
        side_required=True,
        requires_enable=False,
        requires_hop_request_id=False,
        joint_names=(
            "thumb_mcp",
            "thumb_ip",
            "thumb_roll",
            "thumb_rotation",
            "index_abd",
            "index_mcp",
            "index_pip",
            "middle_abd",
            "middle_mcp",
            "middle_pip",
            "ring_abd",
            "ring_mcp",
            "ring_pip",
            "pinky_abd",
            "pinky_mcp",
            "pinky_dip",
        ),
        open_percent=(
            100.0, 100.0, 0.0, 0.0,
            50.0, 100.0, 100.0,
            50.0, 100.0, 100.0,
            50.0, 100.0, 100.0,
            50.0, 100.0, 100.0,
        ),
        close_stage1_percent=(
            100.0, 100.0, 0.0, 0.0,
            50.0, 0.0, 0.0,
            50.0, 0.0, 0.0,
            50.0, 0.0, 0.0,
            50.0, 0.0, 0.0,
        ),
        close_percent=(
            0.0, 0.0, 100.0, 100.0,
            50.0, 0.0, 0.0,
            50.0, 0.0, 0.0,
            50.0, 0.0, 0.0,
            50.0, 0.0, 0.0,
        ),
    ),
    "L30": ModelSpec(
        model="L30",
        default_protocol="legacy",
        supported_protocols=("legacy", "l30_z"),
        default_transport="can_fd",
        supported_transports=("can_fd",),
        side_required=False,
        requires_enable=True,
        requires_hop_request_id=False,
        joint_names=(
            "thumb_root",
            "thumb_tip",
            "thumb_abd",
            "thumb_rotation",
            "ring_abd",
            "ring_tip",
            "ring_root",
            "middle_root",
            "middle_tip",
            "pinky_root",
            "pinky_tip",
            "pinky_abd",
            "middle_abd",
            "index_abd",
            "index_root",
            "index_tip",
            "wrist",
        ),
        open_percent=(
            100.0, 100.0, 0.0, 0.0,
            50.0, 100.0, 100.0,
            100.0, 100.0,
            100.0, 100.0,
            50.0, 50.0, 50.0,
            100.0, 100.0,
            50.0,
        ),
        close_stage1_percent=(
            100.0, 100.0, 0.0, 0.0,
            50.0, 0.0, 0.0,
            0.0, 0.0,
            0.0, 0.0,
            50.0, 50.0, 50.0,
            0.0, 0.0,
            50.0,
        ),
        close_percent=(
            0.0, 0.0, 100.0, 100.0,
            50.0, 0.0, 0.0,
            0.0, 0.0,
            0.0, 0.0,
            50.0, 50.0, 50.0,
            0.0, 0.0,
            50.0,
        ),
    ),
    "O30": ModelSpec(
        model="O30",
        default_protocol="hop",
        supported_protocols=("hop",),
        default_transport="can_fd",
        supported_transports=("can", "can_fd"),
        side_required=True,
        requires_enable=False,
        requires_hop_request_id=False,
        joint_names=(
            "thumb_rotation",
            "thumb_roll",
            "index_abd",
            "middle_abd",
            "ring_abd",
            "pinky_abd",
            "thumb_root1",
            "index_root1",
            "middle_root1",
            "ring_root1",
            "pinky_root1",
            "index_root2",
            "middle_root2",
            "ring_root2",
            "pinky_root2",
            "thumb_tip",
            "index_tip",
            "middle_tip",
            "ring_tip",
            "pinky_tip",
        ),
        open_percent=(
            0.0, 0.0,
            50.0, 50.0, 50.0, 50.0,
            100.0, 100.0, 100.0, 100.0, 100.0,
            100.0, 100.0, 100.0, 100.0,
            100.0, 100.0, 100.0, 100.0, 100.0,
        ),
        close_stage1_percent=(
            0.0, 0.0,
            50.0, 50.0, 50.0, 50.0,
            100.0, 0.0, 0.0, 0.0, 0.0,
            0.0, 0.0, 0.0, 0.0,
            100.0, 0.0, 0.0, 0.0, 0.0,
        ),
        close_percent=(
            100.0, 100.0,
            50.0, 50.0, 50.0, 50.0,
            0.0, 0.0, 0.0, 0.0, 0.0,
            0.0, 0.0, 0.0, 0.0,
            0.0, 0.0, 0.0, 0.0, 0.0,
        ),
    ),
    "A30": ModelSpec(
        model="A30",
        default_protocol="hop",
        supported_protocols=("hop",),
        default_transport="can_fd",
        supported_transports=("can", "can_fd"),
        side_required=True,
        requires_enable=False,
        requires_hop_request_id=True,
        joint_names=(
            "thumb_roll",
            "thumb_yaw",
            "index_yaw",
            "middle_yaw",
            "ring_yaw",
            "pinky_yaw",
            "thumb_cmc",
            "index_mcp",
            "middle_mcp",
            "ring_mcp",
            "pinky_mcp",
            "thumb_mcp",
            "index_pip",
            "middle_pip",
            "ring_pip",
            "pinky_pip",
            "thumb_ip",
            "index_dip",
            "middle_dip",
            "ring_dip",
            "pinky_dip",
        ),
        open_percent=(
            50.0, 50.0, 50.0, 50.0, 50.0, 50.0,
            100.0, 100.0, 100.0, 100.0, 100.0,
            100.0, 100.0, 100.0, 100.0, 100.0,
            100.0, 100.0, 100.0, 100.0, 100.0,
        ),
        close_stage1_percent=(
            50.0, 50.0, 50.0, 50.0, 50.0, 50.0,
            100.0, 0.0, 0.0, 0.0, 0.0,
            100.0, 0.0, 0.0, 0.0, 0.0,
            100.0, 0.0, 0.0, 0.0, 0.0,
        ),
        close_percent=(
            50.0, 50.0, 50.0, 50.0, 50.0, 50.0,
            0.0, 0.0, 0.0, 0.0, 0.0,
            0.0, 0.0, 0.0, 0.0, 0.0,
            0.0, 0.0, 0.0, 0.0, 0.0,
        ),
    ),
}


@dataclass(frozen=True)
class SdkBundle:
    """Loaded `linkerbot_hand` + `linkerbot_transport` symbols."""

    hand_module: Any
    HandDevice: Any
    DeviceConfig: Any
    TransportKind: Any
    discover_hands: Any
    DiscoveryConfig: Any
    CANTransport: Any
    SocketCANFDTransport: Any
    get_declared_capabilities: Any


def _has_package(directory: str, pkg: str) -> bool:
    return os.path.isfile(os.path.join(directory, pkg, "__init__.py"))


def sdk_source_dirs(env: Mapping[str, str] | None = None) -> list[str]:
    """Return ordered SDK source directories to prepend to `sys.path`.

    Resolution order matches `litegrip_compat.sdk_source_dir()`:
      1. `LINKERBOT_SDK` override (supports `<dir>` or `<dir>/src` layout); if
         that directory omits `linkerbot_transport`, append the vendored copy so
         single-repo overrides still resolve the transport package.
      2. Vendored `litearm-vr-follow/vendor/` directory.
      3. Empty list (fall back to packages installed in `site-packages`).
    """
    environ = os.environ if env is None else env
    raw_override = (environ.get("LINKERBOT_SDK") or "").strip()
    if raw_override:
        expanded = os.path.expanduser(raw_override)
        for cand in (expanded, os.path.join(expanded, "src")):
            if _has_package(cand, "linkerbot_hand"):
                dirs = [cand]
                if not _has_package(cand, "linkerbot_transport") and _has_package(
                    _VENDOR_DIR, "linkerbot_transport"
                ):
                    dirs.append(_VENDOR_DIR)
                return dirs
    if _has_package(_VENDOR_DIR, "linkerbot_hand"):
        return [_VENDOR_DIR]
    return []


def load_sdk(env: Mapping[str, str] | None = None) -> SdkBundle:
    """Load `linkerbot_hand` and `linkerbot_transport` with actionable errors."""
    dirs = sdk_source_dirs(env)
    for path in reversed(dirs):
        if path in sys.path:
            sys.path.remove(path)
        sys.path.insert(0, path)

    searched = [
        "$LINKERBOT_SDK (and $LINKERBOT_SDK/src)",
        _VENDOR_DIR,
        "python3 site-packages",
    ]
    try:
        import linkerbot_hand  # noqa: PLC0415
        from linkerbot_hand.capabilities.registry import (  # noqa: PLC0415
            get_declared_capabilities,
        )
        from linkerbot_transport.can import CANTransport  # noqa: PLC0415
        from linkerbot_transport.canfd import SocketCANFDTransport  # noqa: PLC0415
    except ModuleNotFoundError as exc:
        missing = exc.name or ""
        if missing == "can" or missing.startswith("can."):
            raise LinkerbotSdkError(
                "Missing Python dependency `python-can` required by linkerbot_hand / "
                "linkerbot_transport.\n"
                "Fix: python3 -m pip install \"python-can>=4.6.1,<5.0\" "
                "(or python3 -m pip install linkerbot-hand)"
            ) from exc
        raise LinkerbotSdkError(
            f"Unable to import `{missing or 'linkerbot_hand'}`.\n"
            f"Searched: {', '.join(searched)}\n"
            "Fix: LINKERBOT_SDK=/path/to/linkerbot-hand-python-sdk/src "
            "or python3 -m pip install linkerbot-hand"
        ) from exc

    return SdkBundle(
        hand_module=linkerbot_hand,
        HandDevice=linkerbot_hand.HandDevice,
        DeviceConfig=linkerbot_hand.DeviceConfig,
        TransportKind=linkerbot_hand.TransportKind,
        discover_hands=linkerbot_hand.discover_hands,
        DiscoveryConfig=linkerbot_hand.DiscoveryConfig,
        CANTransport=CANTransport,
        SocketCANFDTransport=SocketCANFDTransport,
        get_declared_capabilities=get_declared_capabilities,
    )


def normalize_model(model: str, *, allow_auto: bool = True) -> str:
    """Validate and canonicalize a Linkerbot hand model string."""
    if not isinstance(model, str) or not model.strip():
        allowed = (("auto",) + SUPPORTED_MODELS) if allow_auto else SUPPORTED_MODELS
        raise ValueError(
            f"Invalid hand model {model!r}; supported: {', '.join(allowed)}"
        )
    key = model.strip().lower()
    if allow_auto and key == "auto":
        return "auto"
    canonical = MODEL_ALIASES.get(key)
    if canonical is None:
        allowed = (("auto",) + SUPPORTED_MODELS) if allow_auto else SUPPORTED_MODELS
        raise ValueError(
            f"Unsupported hand model {model!r}; supported: {', '.join(allowed)}"
        )
    return canonical


def _enum_value(value: Any) -> Any:
    return value.value if hasattr(value, "value") else value


def _validate_positive_float(name: str, value: float, *, allow_zero: bool = False) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError(f"{name} must be a finite number, got {value!r}")
    fval = float(value)
    if allow_zero:
        if fval < 0.0:
            raise ValueError(f"{name} must be >= 0, got {value!r}")
    elif fval <= 0.0:
        raise ValueError(f"{name} must be > 0, got {value!r}")
    return fval


def _resolve_protocol_and_transport(
    spec: ModelSpec,
    transport: str,
    protocol: str,
) -> tuple[str, str]:
    if protocol == "auto":
        if spec.model in ("L6", "O6") and transport == "can_fd":
            eff_protocol = "hop"
        else:
            eff_protocol = spec.default_protocol
    else:
        eff_protocol = protocol

    if eff_protocol not in spec.supported_protocols:
        raise ValueError(
            f"Model {spec.model} does not support protocol {eff_protocol!r} "
            f"(supported: {', '.join(spec.supported_protocols)})"
        )

    if transport == "auto":
        if spec.model in ("L6", "O6") and eff_protocol == "hop":
            eff_transport = "can_fd"
        else:
            eff_transport = spec.default_transport
    else:
        eff_transport = transport

    if eff_protocol == "legacy" and spec.model in ("L6", "O6"):
        valid_transports: tuple[str, ...] = ("can",)
    else:
        valid_transports = spec.supported_transports

    if eff_transport not in valid_transports:
        raise ValueError(
            f"Model {spec.model} (protocol={eff_protocol}) does not support "
            f"transport {eff_transport!r} (supported: {', '.join(valid_transports)})"
        )
    return eff_protocol, eff_transport


class LinkerbotHandAdapter:
    """Thread-safe lifecycle and open/close preset adapter over `linkerbot_hand`."""

    def __init__(
        self,
        can: str = "can0",
        model: str = "auto",
        transport: str = "auto",
        protocol: str = "auto",
        hop_request_id: int | None = None,
        thumb_delay_s: float = 0.35,
        command_timeout_s: float = 1.0,
        sdk: SdkBundle | None = None,
        sleep_fn: Callable[[float], None] = time.sleep,
        discovery_timeout_s: float = 5.0,
    ) -> None:
        if not isinstance(can, str) or not can.strip():
            raise ValueError(f"CAN interface must be a non-empty string, got {can!r}")
        self._can = can.strip()
        self._model = normalize_model(model, allow_auto=True)

        norm_transport = transport.strip().lower() if isinstance(transport, str) else ""
        if norm_transport not in VALID_TRANSPORTS:
            raise ValueError(
                f"Invalid transport {transport!r}; supported: {', '.join(VALID_TRANSPORTS)}"
            )
        self._transport = norm_transport

        norm_protocol = protocol.strip().lower() if isinstance(protocol, str) else ""
        if norm_protocol not in VALID_PROTOCOLS:
            raise ValueError(
                f"Invalid protocol {protocol!r}; supported: {', '.join(VALID_PROTOCOLS)}"
            )
        self._protocol = norm_protocol

        if hop_request_id is not None:
            if (
                isinstance(hop_request_id, bool)
                or not isinstance(hop_request_id, int)
                or not 0 <= hop_request_id <= MAX_HOP_REQUEST_ID
            ):
                raise ValueError(
                    f"hop_request_id must be an int in 0x000..0x3FE, got {hop_request_id!r}"
                )
        self._hop_request_id = hop_request_id

        self._thumb_delay_s = _validate_positive_float(
            "thumb_delay_s", thumb_delay_s, allow_zero=True
        )
        self._command_timeout_s = _validate_positive_float(
            "command_timeout_s", command_timeout_s, allow_zero=False
        )
        self._discovery_timeout_s = _validate_positive_float(
            "discovery_timeout_s", discovery_timeout_s, allow_zero=False
        )
        self._sleep = sleep_fn

        if self._model != "auto":
            spec = MODEL_SPECS[self._model]
            _resolve_protocol_and_transport(spec, self._transport, self._protocol)
            if spec.requires_hop_request_id and self._hop_request_id is None:
                raise ValueError(
                    f"Model {spec.model} requires --hop-request-id in explicit mode "
                    "(or use --model auto to discover it)"
                )

        # Load SDK eagerly so missing SDK / python-can fails fast at startup.
        self._sdk = sdk if sdk is not None else load_sdk()
        self._lock = threading.Lock()
        self._devices: dict[str, tuple[Any, ModelSpec]] = {}

    @property
    def can(self) -> str:
        return self._can

    @property
    def model(self) -> str:
        return self._model

    def connected_models(self) -> dict[str, str]:
        with self._lock:
            return {side: spec.model for side, (_dev, spec) in self._devices.items()}

    def _select_candidate(self, report: Any, side: str) -> Any:
        verified = tuple(getattr(report, "verified_candidates", ()) or ())
        if not verified:
            failures = tuple(getattr(report, "failures", ()) or ())
            detail = ""
            if failures:
                msgs = [str(getattr(f, "message", f)) for f in failures[:3]]
                detail = f" (failures: {'; '.join(msgs)})"
            raise RuntimeError(
                f"No verified Linkerbot hand discovered on {self._can} for {side} side{detail}"
            )

        exact: list[Any] = []
        l30_reported: list[Any] = []
        l30_generic: list[Any] = []
        seen: list[str] = []

        for cand in verified:
            ident = cand.identity
            c_model = normalize_model(ident.model, allow_auto=False)
            c_side = _enum_value(ident.side)
            c_reported = _enum_value(getattr(cand, "reported_side", None))
            seen.append(f"{c_model}({c_side or c_reported or 'unspecified'})")
            if c_model == "L30" or c_side in (None, "not_applicable"):
                if c_reported == side:
                    l30_reported.append(cand)
                elif c_reported in (None, "not_applicable"):
                    l30_generic.append(cand)
            elif c_side == side:
                exact.append(cand)

        for tier in (exact, l30_reported, l30_generic):
            if len(tier) == 1:
                return tier[0]
            if len(tier) > 1:
                matches = ", ".join(
                    f"{c.identity.model}({_enum_value(c.identity.side) or 'n/a'})"
                    for c in tier
                )
                raise RuntimeError(
                    f"Ambiguous Linkerbot hands discovered on {self._can} for {side} side: "
                    f"{matches}; specify --model explicitly"
                )

        raise RuntimeError(
            f"No Linkerbot hand matching {side} side on {self._can}; "
            f"discovered: {', '.join(seen)}"
        )

    def _open_discovered(self, side: str) -> tuple[Any, ModelSpec]:
        cfg = self._sdk.DiscoveryConfig(
            channels=(self._can,),
            backends=("socketcan",),
            total_timeout_s=self._discovery_timeout_s,
        )
        report = self._sdk.discover_hands(cfg)
        cand = self._select_candidate(report, side)
        canonical = normalize_model(cand.identity.model, allow_auto=False)
        spec = MODEL_SPECS[canonical]
        device = cand.create_hand_device()
        try:
            device.open()
            if spec.requires_enable:
                device.enable().wait(timeout=self._command_timeout_s)
        except Exception:
            self._safe_close(device)
            raise
        return device, spec

    def _open_explicit(self, side: str) -> tuple[Any, ModelSpec]:
        spec = MODEL_SPECS[self._model]
        eff_protocol, eff_transport = _resolve_protocol_and_transport(
            spec, self._transport, self._protocol
        )
        if eff_transport == "can_fd":
            transport_obj = self._sdk.SocketCANFDTransport(self._can)
        else:
            transport_obj = self._sdk.CANTransport(self._can)

        config_obj = None
        if eff_protocol == "hop":
            hop_kind = (
                self._sdk.TransportKind.CAN
                if eff_transport == "can"
                else self._sdk.TransportKind.CAN_FD
            )
            cfg_kwargs: dict[str, Any] = {"hop_transport": hop_kind}
            if self._hop_request_id is not None:
                cfg_kwargs["hop_request_id"] = self._hop_request_id
                if spec.model == "O30":
                    cfg_kwargs["o30_request_id"] = self._hop_request_id
            config_obj = self._sdk.DeviceConfig(**cfg_kwargs)

        device = self._sdk.HandDevice(
            model=spec.model,
            side=side if spec.side_required else None,
            transport=transport_obj,
            protocol=eff_protocol,
            config=config_obj,
        )
        try:
            device.open()
            if spec.requires_enable:
                device.enable().wait(timeout=self._command_timeout_s)
        except Exception:
            self._safe_close(device)
            raise
        return device, spec

    def _get_or_open(self, side: str) -> tuple[Any, ModelSpec]:
        with self._lock:
            cached = self._devices.get(side)
        if cached is not None:
            return cached
        pair = (
            self._open_discovered(side)
            if self._model == "auto"
            else self._open_explicit(side)
        )
        with self._lock:
            self._devices[side] = pair
        return pair

    def _evict(self, side: str) -> None:
        with self._lock:
            cached = self._devices.pop(side, None)
        if cached is not None:
            self._safe_close(cached[0])

    @staticmethod
    def _safe_close(device: Any) -> None:
        try:
            device.close()
        except Exception:  # noqa: BLE001 - best-effort cleanup
            pass

    def execute(self, side: str, action: str) -> str:
        """Execute `open` or `close` for `side` (`left`/`right`). Returns resolved model."""
        if side not in ("left", "right"):
            raise ValueError(f"bad side {side!r}")
        if action not in ("open", "close"):
            raise ValueError(f"bad action {action!r}")

        device, spec = self._get_or_open(side)
        try:
            if action == "open":
                device.set_percent_angles(spec.open_percent).wait(
                    timeout=self._command_timeout_s
                )
            else:
                if (
                    self._thumb_delay_s > 0.0
                    and spec.close_stage1_percent != spec.close_percent
                ):
                    device.set_percent_angles(spec.close_stage1_percent).wait(
                        timeout=self._command_timeout_s
                    )
                    self._sleep(self._thumb_delay_s)
                device.set_percent_angles(spec.close_percent).wait(
                    timeout=self._command_timeout_s
                )
        except Exception:
            self._evict(side)
            raise
        return spec.model

    def close(self) -> None:
        """Close all cached `HandDevice` instances safely."""
        with self._lock:
            items = list(self._devices.values())
            self._devices.clear()
        seen_ids: set[int] = set()
        for device, _spec in items:
            obj_id = id(device)
            if obj_id in seen_ids:
                continue
            seen_ids.add(obj_id)
            self._safe_close(device)
