from pathlib import Path

import pytest

from shipnav.ship_model.upstream_patches import corrected_wake_fraction, patch_pymaneuvering_source


def test_corrected_wake_fraction_matches_straight_ahead_value_at_zero_beta():
    assert corrected_wake_fraction(0.35, 2.0, 1.6, 0.0) == pytest.approx(0.35)
    assert corrected_wake_fraction(0.35, 2.0, 1.1, 0.0) == pytest.approx(0.35)


def test_corrected_wake_fraction_approaches_c2_as_beta_grows():
    actual = corrected_wake_fraction(0.35, 2.0, 1.6, 100.0)
    assert actual == pytest.approx(1.0 - 0.65 * 1.6)


def test_patch_pymaneuvering_source_applies_exact_parenthesis_fix(tmp_path: Path):
    path = tmp_path / "dynamics.py"
    path.write_text(
        "tmp = 1-math.exp(-p.C_1*abs(beta_P))*(C_2-1)" + chr(10)
        + "w_P = 1-(1-p.w_P0)*(1+tmp)" + chr(10),
        encoding="utf-8",
    )
    assert patch_pymaneuvering_source(path) is True
    assert "tmp = (1-math.exp(-p.C_1*abs(beta_P)))*(C_2-1)" in path.read_text(encoding="utf-8")
    assert patch_pymaneuvering_source(path) is False


def test_patch_pymaneuvering_source_fails_closed_on_unknown_source(tmp_path: Path):
    path = tmp_path / "dynamics.py"
    path.write_text("tmp = unknown_formula(beta_P)" + chr(10), encoding="utf-8")
    with pytest.raises(RuntimeError, match="does not match"):
        patch_pymaneuvering_source(path)
