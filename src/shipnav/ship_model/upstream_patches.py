"""Audited, version-pinned source patches for upstream maneuvering packages."""
from __future__ import annotations

from importlib.metadata import PackageNotFoundError, distribution
from math import exp, isfinite
import sys
from pathlib import Path

PYMANEUVERING_PATCH_ID = "pymaneuvering-2.0.1-mmg-wake-fraction-parentheses-fix"
PYMANEUVERING_EXPECTED_VERSION = "2.0.1"
_OLD = "tmp = 1-math.exp(-p.C_1*abs(beta_P))*(C_2-1)"
_NEW = "tmp = (1-math.exp(-p.C_1*abs(beta_P)))*(C_2-1)"


def corrected_wake_fraction(w_p0: float, c1: float, c2: float, beta_p_rad: float) -> float:
    """Yasukawa & Yoshimura (2015), Eq. (16)."""
    if not all(isfinite(x) for x in (w_p0, c1, c2, beta_p_rad)):
        raise ValueError("Wake-fraction inputs must all be finite.")
    if not 0.0 <= w_p0 < 1.0:
        raise ValueError("w_p0 must be in [0, 1).")
    if c1 <= 0.0 or c2 <= 0.0:
        raise ValueError("C1 and C2 must be positive.")
    ratio = 1.0 + (1.0 - exp(-c1 * abs(beta_p_rad))) * (c2 - 1.0)
    return 1.0 - (1.0 - w_p0) * ratio


def patch_pymaneuvering_source(source_path: Path) -> bool:
    """Apply the exact source correction; fail closed on any unknown upstream text."""
    source = source_path.read_text(encoding="utf-8")
    old_count, new_count = source.count(_OLD), source.count(_NEW)
    if old_count == 0 and new_count == 1:
        return False
    if old_count != 1 or new_count != 0:
        raise RuntimeError(
            "Pinned pymaneuvering MMG dynamics source does not match the audited "
            f"wake-fraction patch precondition (old={old_count}, corrected={new_count})."
        )
    source_path.write_text(source.replace(_OLD, _NEW, 1), encoding="utf-8")
    return True


def apply_installed_pymaneuvering_patches() -> dict[str, str | bool]:
    """Patch the pinned pymaneuvering install before importing MMGModel."""
    try:
        package = distribution("pymaneuvering")
    except PackageNotFoundError as exc:
        # Unit tests inject lightweight fake modules without distribution metadata.
        # Never skip for a real imported package: that would silently run unpatched dynamics.
        fake_module = sys.modules.get("pymaneuvering")
        if fake_module is not None and getattr(fake_module, "__spec__", None) is None:
            return {
                "patch_id": PYMANEUVERING_PATCH_ID,
                "upstream_version": "fake-test-module",
                "source_path": "",
                "applied_this_call": False,
                "status": "skipped_fake_test_module",
            }
        raise RuntimeError(
            "pymaneuvering is not installed; install it with uv sync --extra pymaneuvering."
        ) from exc
    if package.version != PYMANEUVERING_EXPECTED_VERSION:
        raise RuntimeError(
            f"{PYMANEUVERING_PATCH_ID} is audited only for pymaneuvering "
            f"{PYMANEUVERING_EXPECTED_VERSION}; found {package.version}."
        )
    source_path = Path(package.locate_file("pymaneuvering/mmg/dynamics.py"))
    if not source_path.is_file():
        raise RuntimeError(f"Cannot locate pymaneuvering MMG dynamics source: {source_path}")
    changed = patch_pymaneuvering_source(source_path)
    return {
        "patch_id": PYMANEUVERING_PATCH_ID,
        "upstream_version": package.version,
        "source_path": str(source_path),
        "applied_this_call": changed,
        "status": "applied" if changed else "already_applied",
    }
