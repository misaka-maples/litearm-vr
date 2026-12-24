# The vendored Linkerbot Hand SDK

This note records where the `linkerbot_hand` package in this directory came from
and how to move it to a new upstream release. Read it before editing anything here.

`hand_server.py` (via `../../linkerbot_adapter.py`) drives Linkerbot dexterous
hands through this SDK. Shipping `linkerbot_hand` and `linkerbot_transport`
in-tree keeps the hand service reproducible from this repository without relying
on a machine-local checkout.

## What is vendored, and from where

| | |
| --- | --- |
| Upstream | <https://github.com/linker-bot/linkerbot-hand-python-sdk> |
| Version | `1.2.0` |
| Commit | `dcdc5afd09c2be591a8110d3602396b9da957a56` |
| License | MIT — `LICENSE` is that commit's file, copied verbatim |

`linkerbot_hand/` holds `src/linkerbot_hand/**` (including `py.typed`) and
`LICENSE`. Upstream's `tests/`, `docs/`, `examples/`, `.github/`, `README*`,
`pyproject.toml`, and `__pycache__/` are deliberately not copied.

## Runtime dependencies

- `linkerbot_transport` is vendored alongside this directory at
  `../linkerbot_transport/` (version `1.0.2`, MIT).
- `python-can>=4.6.1,<5.0` (LGPL-3.0-or-later) is **not** vendored and must be
  installed on the host running `hand_server.py` for SocketCAN / CAN FD control.
  `pyserial>=3.5,<4.0` is only needed for RS485 / SLCAN workflows (not used by
  `hand_server.py`).

## Do not edit these files

An edit here is a fork of upstream that nothing records, and the next re-vendor
replaces the whole tree and would silently drop it. Fix issues upstream and
re-vendor, or isolate service-level adaptation in `../../linkerbot_adapter.py`.

`../../test_hand_server.py` recomputes the tree hash below and fails when a file
no longer matches it.

## Tree hash

```text
e27ee786a149fa6d30a4d56ce2b801ba28530079718bd6086d3557849090264d
```

The recipe: take every file under `linkerbot_hand/` except this note and
`__pycache__`, ordered by its POSIX path relative to `linkerbot_hand/`; feed
each path, a newline, then the file's bytes into one SHA-256 stream; read the
hex digest.

```bash
python3 - <<'PY'
import hashlib, pathlib
root = pathlib.Path("linkerbot_hand")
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

Run from `litearm-vr-follow/vendor/`. Replace `NEW_SHA` with the upstream release
commit you are moving to.

```bash
rm -rf linkerbot_hand
git -C /path/to/linkerbot-hand-python-sdk archive --format=tar NEW_SHA src/linkerbot_hand \
    | tar -x -C . --strip-components=1
git -C /path/to/linkerbot-hand-python-sdk show NEW_SHA:LICENSE > linkerbot_hand/LICENSE
```

Then, in one commit:

1. Update the version, commit, and tree hash above (and `LINKERBOT_HAND_REF` in
   `packaging/sdk-pins.env` and `THIRD_PARTY_NOTICES.md`).
2. Update `TREE_HASH_HAND` in `../../test_hand_server.py`.
3. Run `python3 ../../test_hand_server.py` and `bash ../../scripts/ci.sh follow`.
