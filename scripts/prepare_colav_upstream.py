#!/usr/bin/env python3
"""Verify the pinned COLAV Simulator submodule and apply its packaging-only patch."""
from __future__ import annotations

import json
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
MANIFEST = ROOT / "configs" / "upstreams.json"
REPO = ROOT / "repos" / "colav-simulator"
PATCH = ROOT / "patches" / "colav-simulator" / "0001-fix-duplicate-wheel-inclusion.patch"


def run(args: list[str], *, check: bool = True) -> subprocess.CompletedProcess[str]:
    return subprocess.run(args, cwd=ROOT, check=check, capture_output=True, text=True)


def main() -> int:
    if not REPO.is_dir() or not (REPO / ".git").exists():
        raise SystemExit(
            "COLAV Simulator submodule is missing. Run: git submodule update --init --recursive"
        )
    manifest = json.loads(MANIFEST.read_text(encoding="utf-8"))
    entry = next(item for item in manifest["repositories"] if item["name"] == "colav-simulator")
    expected = entry["pinned_revision"]
    actual = run(["git", "-C", str(REPO), "rev-parse", "HEAD"]).stdout.strip()
    if actual != expected:
        raise SystemExit(f"COLAV submodule revision mismatch: expected {expected}, got {actual}")
    if not PATCH.is_file():
        raise SystemExit(f"Packaging patch is missing: {PATCH}")

    reverse_check = run(
        ["git", "-C", str(REPO), "apply", "--reverse", "--check", str(PATCH)],
        check=False,
    )
    if reverse_check.returncode == 0:
        print(f"COLAV packaging patch already applied at {actual}")
        return 0

    forward_check = run(
        ["git", "-C", str(REPO), "apply", "--check", str(PATCH)],
        check=False,
    )
    if forward_check.returncode != 0:
        raise SystemExit(
            "COLAV packaging patch does not apply cleanly to the pinned upstream revision. "
            + forward_check.stderr
        )
    run(["git", "-C", str(REPO), "apply", str(PATCH)])
    print(f"Applied packaging-only patch to COLAV Simulator {actual}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
