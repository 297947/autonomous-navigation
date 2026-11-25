#!/usr/bin/env python3
"""Run the MPAPF MATLAB demo in its isolated upstream checkout."""

from __future__ import annotations

import argparse
import shutil
import subprocess
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--repo", type=Path, default=ROOT / "repos" / "MPAPF-ship-collision-avoidance-method")
    parser.add_argument("--matlab", default="matlab", help="MATLAB executable.")
    parser.add_argument("--script", default="case1_1.m")
    args = parser.parse_args()

    executable = shutil.which(args.matlab)
    if executable is None:
        raise SystemExit("MATLAB executable not found. MATLAB R2021a+ and required toolboxes are needed.")

    repo = args.repo.resolve()
    script = repo / args.script
    if not script.exists():
        raise SystemExit(f"MPAPF script not found: {script}. Fetch upstream first.")

    matlab_command = f"cd('{repo.as_posix()}'); run('{args.script}')"
    return subprocess.run([executable, "-batch", matlab_command], cwd=repo, check=False).returncode


if __name__ == "__main__":
    raise SystemExit(main())
