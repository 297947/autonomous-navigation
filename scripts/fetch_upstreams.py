#!/usr/bin/env python3
"""Clone approved upstream repositories and record exact commit hashes.

The script refuses repositories whose license is not verified. Pinned revisions
are checked out detached for reproducibility; unpinned projects track their default
branch. Existing clones are never overwritten unless --update is specified.
"""
from __future__ import annotations

import argparse
import json
import subprocess
from datetime import datetime, timezone
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
MANIFEST = ROOT / "configs" / "upstreams.json"
REPOS = ROOT / "repos"
LOCKFILE = ROOT / "docs" / "upstream-lock.json"


def run(command: list[str], cwd: Path | None = None) -> str:
    completed = subprocess.run(
        command,
        cwd=cwd,
        check=True,
        capture_output=True,
        text=True,
    )
    return completed.stdout.strip()


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--update", action="store_true", help="Fetch upstream refs before checkout.")
    parser.add_argument("--dry-run", action="store_true", help="Print commands without executing them.")
    parser.add_argument("--only", nargs="*", help="Limit to named repositories.")
    args = parser.parse_args()

    manifest = json.loads(MANIFEST.read_text(encoding="utf-8"))
    REPOS.mkdir(parents=True, exist_ok=True)
    records: dict[str, dict] = {}

    for item in manifest["repositories"]:
        name = item["name"]
        if args.only and name not in args.only:
            continue
        if not item.get("fetch_allowed", False):
            print(f"SKIP {name}: license not verified or fetch not approved.")
            continue

        destination = REPOS / name
        pinned_revision = item.get("pinned_revision")
        if args.dry_run:
            if destination.exists():
                print(f"EXISTS {destination}")
                if args.update:
                    print(f"git -C {destination} fetch --all --tags")
                if pinned_revision:
                    print(f"git -C {destination} fetch origin {pinned_revision}")
                    print(f"git -C {destination} checkout --detach {pinned_revision}")
                elif args.update:
                    print(f"git -C {destination} pull --ff-only")
            else:
                print(f"git clone {item['url']} {destination}")
                if pinned_revision:
                    print(f"git -C {destination} checkout --detach {pinned_revision}")
            continue

        if destination.exists():
            if not (destination / ".git").exists():
                raise RuntimeError(f"{destination} exists but is not a Git repository.")
            if args.update:
                run(["git", "fetch", "--all", "--tags"], cwd=destination)
            if pinned_revision:
                # Fetch the exact commit even when the clone was created from another shallow/ref state.
                run(["git", "fetch", "origin", pinned_revision], cwd=destination)
                run(["git", "checkout", "--detach", pinned_revision], cwd=destination)
            elif args.update:
                run(["git", "pull", "--ff-only"], cwd=destination)
        else:
            run(["git", "clone", item["url"], str(destination)])
            if pinned_revision:
                run(["git", "checkout", "--detach", pinned_revision], cwd=destination)

        commit = run(["git", "rev-parse", "HEAD"], cwd=destination)
        if pinned_revision and commit != pinned_revision:
            raise RuntimeError(f"{name}: expected pinned commit {pinned_revision}, got {commit}")
        license_candidates = ["LICENSE", "LICENSE.md", "LICENSE.txt", "COPYING"]
        license_file = next((candidate for candidate in license_candidates if (destination / candidate).is_file()), None)
        declared_license = item.get("license", "UNVERIFIED")
        if declared_license not in {"UNVERIFIED", "NO LICENSE FILE FOUND (unlicensed repository)"} and license_file is None:
            raise RuntimeError(f"{name}: manifest declares {declared_license}, but no LICENSE/COPYING file exists.")
        branch = run(["git", "branch", "--show-current"], cwd=destination)
        commit_time = run(["git", "show", "-s", "--format=%cI", "HEAD"], cwd=destination)
        records[name] = {
            "url": item["url"],
            "license": item["license"],
            "license_file": license_file,
            "commit": commit,
            "branch": branch,
            "commit_time": commit_time,
            "pinned_revision": pinned_revision,
            "pinned_version": item.get("pinned_version"),
            "fetched_at_utc": datetime.now(timezone.utc).isoformat(),
        }
        print(f"OK {name}: {commit}")

    if not args.dry_run:
        existing = {}
        if LOCKFILE.exists():
            existing = json.loads(LOCKFILE.read_text(encoding="utf-8"))
        existing.update(records)
        LOCKFILE.write_text(
            json.dumps(existing, ensure_ascii=False, indent=2) + "\n",
            encoding="utf-8",
        )
        print(f"Wrote commit record: {LOCKFILE}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
