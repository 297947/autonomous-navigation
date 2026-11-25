#!/usr/bin/env python3
"""Run the upstream RLMPC anti-grounding NMPC example in its own environment."""

from __future__ import annotations

import argparse
import subprocess
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--repo", type=Path, default=ROOT / "repos" / "rlmpc")
    parser.add_argument("--python", default="python", help="Python executable from the RLMPC environment.")
    args = parser.parse_args()

    repo = args.repo.resolve()
    example = repo / "run_examples" / "run_antigrounding_nmpc_near_land_tracking.py"
    if not example.exists():
        raise SystemExit(f"RLMPC checkout not found: {example}. Fetch upstream first.")
    return subprocess.run([args.python, str(example)], cwd=repo, check=False).returncode


if __name__ == "__main__":
    raise SystemExit(main())
