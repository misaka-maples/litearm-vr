English | [简体中文](gripper-sdk-compat.zh-CN.md)

# Switching the gripper SDK and its compatibility layer (`vendor/litegrip` + `litegrip_compat.py`)

This note explains how `litearm-vr-follow` moves to a new litegrip-python branch,
and why the control loop (`gripper_server.py`) does not have to change with it.
It is written for the people maintaining the gripper service.

## Summary

- The bundled SDK is now litegrip-python's `test/device-validation-20261125`
  branch (commit `e206ea6`), copied byte for byte into `vendor/litegrip`; the
  provenance and tree hash are recorded in that directory's `VENDORED.md`.
- The new SDK removed three 1.x entry points the control loop relies on. They
  are restored by `litegrip_compat.py` — **the SDK itself is untouched**, so a
  new SDK version only changes this layer.
- `gripper_server.py` imports only `litegrip_compat`, never `litegrip` or
  `litegrip.teleop` directly.

## Why the layer exists

The control loop was written against litegrip-python **1.x**'s public entry
points. The new branch deleted the teleoperation stack (`teleop.py` /
`zenoh_link.py` / `trajectory.py`) in `4a28a4f`, and the refactor folded several
of the remaining ones away:

| 1.x entry point (used by the loop) | New SDK | What the layer does |
| --- | --- | --- |
| `LiteGrip.send_mit_frame(q, kp, kd, dq=0, tau=0)` | renamed to the private `_send_mit_frame` | same-named method forwards to the private entry (also works on the old SDK) |
| `LiteGrip.poll(timeout_s=0) -> bool` | only on the CAN layer: `LiteGrip._can.poll(...)` | forwards to `poll` when present, otherwise to `_can.poll` |
| `litegrip.teleop.rad_to_openness(rad, cfg)` | removed with `teleop.py` | verbatim copy of the v1.3.1 implementation (with `travel_mm` / `_clamp01`) |
| `LiteGrip(mst_id=None)` | `mst_id` must be an `int` | omits the keyword when `None`, letting the SDK use its default |
| everything else (`config` / `connect` / `enable` / `get_state` / `load_calibration` / `open` / `close` / `disconnect` …) | still present | forwarded unchanged by `__getattr__`, with no second wrapper |

Only the shape of the entries is restored; frame layout, calibration
conversion, and the motor protocol still belong to the SDK alone.

## Loading order

`litegrip_compat.sdk_source_dir()` searches in this order:

1. the directory named by `LITEGRIP_SDK` (it must contain
   `litegrip/__init__.py`; a broken path is ignored);
2. the bundled `vendor/`;
3. otherwise, an installed `litegrip` package.

A source directory that is found is inserted at the **front of `sys.path`**, so
it wins over an older copy in site-packages. The bridge package points
`LITEGRIP_SDK` at `sdk/litegrip-python/src`, which matches the pin in
`packaging/sdk-pins.env`.

`run_gripper_server.sh` probes in the same order; when nothing is found it names
the candidates and exits with an error instead of "process exits immediately,
downstream only sees Connection refused".

## What not to do

- **Do not edit anything under `vendor/litegrip`.** The next re-vendor copies
  the whole tree over it, and `test_litegrip_compat.py` fails the tree-hash
  check. Fix it upstream and re-vendor.
- **Do not put teleoperation back into the SDK.** The teleoperation engine
  lives in the teleoperation repository's own middle layer
  (`litearm-teleop-isomorphic`); this repository only needs "read one frame,
  send one frame".
- **Do not import `litegrip` from the control loop.** Version differences are
  allowed only inside the compatibility layer.

## Moving to a new SDK

1. Replace the directory wholesale following `vendor/litegrip/VENDORED.md`
   (use `git archive <sha> src/litegrip`; do not copy a checked-out working
   tree).
2. Update the commit, date, and tree hash in `VENDORED.md`, and the
   `LITEGRIP_PYTHON_REF` pin in `packaging/sdk-pins.env`.
3. Run `python3 test_litegrip_compat.py`: tree hash, clean-interpreter import,
   restored 1.x entries, and `rad_to_openness` for both mountings.
4. Run `bash scripts/ci.sh follow`: control loop, status messages, and measured
   state together.
5. Read `git log --oneline <old sha>..<new sha>` and decide whether the layer
   needs another entry point.
