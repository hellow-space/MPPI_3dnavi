#!/usr/bin/env python3
"""Standalone entrypoint for 3-column rosbag2 verification."""

from pathlib import Path
import sys

PROJECT_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(PROJECT_ROOT / "scripts"))

from nav_ctl.cli import main  # noqa: E402

if __name__ == "__main__":
    sys.exit(main(["--project-root", str(PROJECT_ROOT), "verify-bag", "--save", *sys.argv[1:]]))
