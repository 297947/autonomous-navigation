#!/usr/bin/env python3
"""Run a CORALL baseline scenario from its isolated upstream checkout."""

from __future__ import annotations

import argparse
import os
import subprocess
import sys
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--repo", type=Path, default=ROOT / "repos" / "CORALL")
    parser.add_argument("--python", default=sys.executable, help="Python executable from the CORALL environment.")
    parser.add_argument("--case", type=int, default=1)
    parser.add_argument("--sim-time", type=float, default=450.0)
    parser.add_argument("--dt", type=float, default=0.1)
    parser.add_argument("--llm", action="store_true", help="Enable upstream LLM decision mode.")
    parser.add_argument("--llm-provider", choices=["openai", "claude"], default=None)
    parser.add_argument("--output-dir", type=Path, default=ROOT / "results" / "corall")
    args = parser.parse_args()

    repo = args.repo.resolve()
    entry = repo / "main.py"
    if not entry.exists():
        raise SystemExit(f"CORALL checkout not found: {entry}. Run scripts/fetch_upstreams.py first.")
    args.output_dir.mkdir(parents=True, exist_ok=True)

    command = [
        args.python,
        str(entry),
        "--case_number", str(args.case),
        "--sim_time", str(args.sim_time),
        "--dt", str(args.dt),
        "--no_animation",
        "--output_dir", str(args.output_dir),
        "--llm", "1" if args.llm else "0",
    ]
    if args.llm_provider:
        command.extend(["--llm_provider", args.llm_provider])
    environment = dict(os.environ)
    environment.setdefault("MPLBACKEND", "Agg")
    return subprocess.run(command, cwd=repo, env=environment, check=False).returncode


if __name__ == "__main__":
    raise SystemExit(main())
