# The vendored Linkerbot Transport SDK

This note records where the `linkerbot_transport` package in this directory came
from and how to move it to a new upstream release. Read it before editing
anything here.

`linkerbot_hand` (`../linkerbot_hand/`) depends on `linkerbot_transport` for
SocketCAN and SocketCAN FD transports. Shipping it in-tree keeps
`run_hand_server.sh` reproducible from this repository without requiring a
machine-local checkout.

## What is vendored, and from where

| | |
| --- | --- |
| Upstream | <https://github.com/linker-bot/linkerbot-transport> |
| Version | `1.0.2` |
| Commit | `2ea1f30bb52ef1db522f39304403277d255da804` |
| License | MIT — `LICENSE` is that commit's file, copied verbatim |

`linkerbot_transport/` holds `src/linkerbot_transport/**` (including `py.typed`)
and `LICENSE`. Upstream's `tests/`, `docs/`, `.github/`, `README*`,
`pyproject.toml`, and `__pycache__/` are deliberately not copied.

## Runtime dependencies

- `python-can>=4.6.1,<5.0` (LGPL-3.0-or-later) is **not** vendored and must be
  installed on the host running `hand_server.py` for SocketCAN / CAN FD control.
  `pyserial>=3.5,<4.0` is only needed for RS485 / SLCAN workflows.

## Do not edit these files

An edit here is a fork of upstream that nothing records, and the next re-vendor
replaces the whole tree and would silently drop it. Fix issues upstream and
re-vendor instead.

`../../test_hand_server.py` recomputes the tree hash below and fails when a file
no longer matches it.

## Tree hash

```text
af7c7a84b1a64bd034b5e63379310c7fb5d0ca8816cf2afafc9e7a405e745e56
```

The recipe: take every file under `linkerbot_transport/` except this note and
`__pycache__`, ordered by its POSIX path relative to `linkerbot_transport/`;
feed each path, a newline, then the file's bytes into one SHA-256 stream; read
the hex digest.

```bash
python3 - <<'PY'
import hashlib, pathlib
root = pathlib.Path("linkerbot_transport")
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
rm -rf linkerbot_transport
git -C /path/to/linkerbot-transport archive --format=tar NEW_SHA src/linkerbot_transport \
    | tar -x -C . --strip-components=1
git -C /path/to/linkerbot-transport show NEW_SHA:LICENSE > linkerbot_transport/LICENSE
```

Then, in one commit:

1. Update the version, commit, and tree hash above (and
   `LINKERBOT_TRANSPORT_REF` in `packaging/sdk-pins.env` and
   `THIRD_PARTY_NOTICES.md`).
2. Update `TREE_HASH_TRANSPORT` in `../../test_hand_server.py`.
3. Run `python3 ../../test_hand_server.py` and `bash ../../scripts/ci.sh follow`.
