#!/usr/bin/env python3
"""Report local upstream checkout and license status without changing files."""
from __future__ import annotations

import argparse
import json
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
MANIFEST = ROOT / "configs" / "upstreams.json"
REPOS = ROOT / "repos"


def git(path: Path, *args: str) -> str:
    result = subprocess.run(
        ["git", "-C", str(path), *args],
        check=True,
        capture_output=True,
        text=True,
    )
    return result.stdout.strip()


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--json", action="store_true")
    args = parser.parse_args()
    manifest = json.loads(MANIFEST.read_text(encoding="utf-8"))
    records = []
    for item in manifest["repositories"]:
        name = item["name"]
        path = REPOS / name
        record = {"name": name, "allowed": item.get("fetch_allowed", False), "status": "NOT_FETCHED"}
        if not record["allowed"]:
            record["status"] = "LICENSE_GATED"
        elif (path / ".git").is_dir():
            try:
                commit = git(path, "rev-parse", "HEAD")
                record["commit"] = commit
                pin = item.get("pinned_revision")
                record["pinned_revision"] = pin
                license_file = next((n for n in ("LICENSE", "LICENSE.md", "LICENSE.txt", "COPYING") if (path / n).is_file()), None)
                record["license_file"] = license_file
                if pin and commit != pin:
                    record["status"] = "REVISION_MISMATCH"
                elif item.get("license") not in {"UNVERIFIED", "NO LICENSE FILE FOUND (unlicensed repository)"} and not license_file:
                    record["status"] = "LICENSE_FILE_MISSING"
                else:
                    record["status"] = "CHECKOUT_OK_NOT_RUNTIME_VERIFIED"
            except subprocess.CalledProcessError as exc:
                record["status"] = f"GIT_ERROR: {exc.stderr.strip()}"
        records.append(record)
    if args.json:
        print(json.dumps(records, ensure_ascii=False, indent=2))
    else:
        print(f"{'Repository':42} {'Status':38} {'Commit':40}")
        print("-" * 124)
        for r in records:
            print(f"{r['name'][:42]:42} {r['status'][:38]:38} {r.get('commit', '')[:40]:40}")
        print("\nA checkout is not runtime verification. Run each upstream's own tests/example and the project adapter tests.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
