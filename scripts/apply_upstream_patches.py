#!/usr/bin/env python3
"""Apply the audited local patch to the pinned pymaneuvering installation."""
from __future__ import annotations
import json
from shipnav.ship_model.upstream_patches import apply_installed_pymaneuvering_patches


def main() -> int:
    print(json.dumps(apply_installed_pymaneuvering_patches(), ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
