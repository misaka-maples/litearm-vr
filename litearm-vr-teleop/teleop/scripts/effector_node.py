#!/usr/bin/env python3
"""Executable wrapper for the independent pluggable end-effector control node."""
import os
import sys

_SRC_DIR = os.path.join(
    os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "src"
)
if _SRC_DIR not in sys.path:
    sys.path.insert(0, _SRC_DIR)

from litearm_teleop.effector_node import main  # noqa: E402

if __name__ == "__main__":
    sys.exit(main())
