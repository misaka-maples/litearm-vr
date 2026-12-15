# The vendored LiteGrip SDK

This note records where the `litegrip` package in this directory came from and
how to move it to a new upstream commit. Read it before editing anything here.

`gripper_server.py` drives the gripper through this SDK. Shipping it in-tree is
what lets `run_gripper_server.sh` work on a machine that has only this
repository; users do not install `litegrip-python`.

## What is vendored, and from where

| | |
| --- | --- |
| Upstream | <https://github.com/nexform-tech/litegrip-python> |
| Commit | `e206ea6870b830a6c2e17d3eb7352ecf4b91544a` (branch `test/device-validation-20261125`, 2026-12-04) |
| License | Apache-2.0 — `LICENSE` is that commit's file, copied verbatim |

`litegrip/` holds the modules, the `can/` subpackage, `py.typed`, and the three
JSON data files the code resolves through `dirname(__file__)`:
`factory_calibration.json`, `calibration_normal.json`, and
`calibration_reverse.json`. The server loads the factory file explicitly; the
other two are upstream's templates and must travel with the code.

Upstream's `tests/`, `.github/`, `.releaserc.json`, `AGENTS.md`, `README*`,
`examples/`, `pyproject.toml`, and `__pycache__/` are deliberately not copied.

## This SDK has no 1.x-only teleop API

The `test/device-validation-20261125` line deleted the teleop stack
(`teleop.py`, `zenoh_link.py`, `trajectory.py`) in upstream commit `4a28a4f`.
`e206ea6` restored only the non-teleop 1.x API surface. Three 1.x entry points
that `gripper_server.py` was written against are still gone:

| 1.x | This SDK |
| --- | --- |
| `LiteGrip.send_mit_frame(q, kp, kd, dq=0, tau=0)` | `_send_mit_frame` (private) |
| `LiteGrip.poll(timeout_s=0)` | only on the CAN layer (`LiteGrip._can.poll`) |
| `litegrip.teleop.rad_to_openness(position_rad, cfg)` | removed with `teleop.py` |
| `LiteGrip(mst_id=None)` | `mst_id` must be an `int` |

`../../litegrip_compat.py` supplies those four (and nothing else) without
editing anything in this directory: it loads the SDK, wraps `LiteGrip` to
restore `send_mit_frame` / `poll` for either SDK generation, and carries a
verbatim copy of `rad_to_openness`. That is the layer to extend when another
1.x entry point is needed — not this tree.

## Do not edit these files

An edit here is a fork of upstream that nothing records, and the next re-vendor
copies each file wholesale and would silently drop it. Fix the SDK upstream and
re-vendor, or record the divergence in this file with its own hash and exclude
it from the tree-hash recipe.

`../../test_litegrip_compat.py` recomputes the tree hash below and fails when a
file no longer matches it.

## Tree hash

```text
385fa02399e601938d2b9d8cd8a957f0e4092691d6ff3cd8f4e444fb6aac96ec
```

The recipe: take every file under `litegrip/` except this note and
`__pycache__`, ordered by its POSIX path relative to `litegrip/`; feed each
path, a newline, then the file's bytes into one SHA-256 stream; read the hex
digest.

```bash
python3 - <<'PY'
import hashlib, pathlib
root = pathlib.Path("litegrip")
h = hashlib.sha256()
for p in sorted(root.rglob("*")):
    if not p.is_file() or "__pycache__" in p.parts or p.name == "VENDORED.md":
        continue
    h.update((p.relative_to(root).as_posix() + "\n").encode())
    h.update(p.read_bytes())
print(h.hexdigest())
PY
```

## How to re-vendor

Run from `litearm-vr-follow/vendor/`. Replace `NEW_SHA` with the upstream
commit you are moving to, and check out upstream first (a checkout sits on
whatever branch it was last switched to, and that branch decides the numbers in
`factory_calibration.json` — ask the commit instead).

```bash
git -C /path/to/litegrip-python fetch origin
NEW_SHA=$(git -C /path/to/litegrip-python rev-parse origin/main)   # or the branch tip
rm -rf litegrip
git -C /path/to/litegrip-python archive --format=tar NEW_SHA src/litegrip \
    | tar -x -C . --strip-components=1
git -C /path/to/litegrip-python show NEW_SHA:LICENSE > litegrip/LICENSE
```

Then, in one commit:

1. Update the commit and date in the table above.
2. Recompute the tree hash with the recipe above and replace the value.
3. Run `python3 ../test_litegrip_compat.py`. It checks the tree hash, imports this
   copy in a clean subprocess, and exercises the compatibility layer.
4. Read `git -C /path/to/litegrip-python log --oneline OLD_SHA..NEW_SHA` before
   trusting the diff. A behaviour change that the control loop does not test for
   will not announce itself.
