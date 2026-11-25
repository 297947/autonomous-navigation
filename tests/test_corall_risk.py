import pytest

from shipnav.local_planner.corall_risk import corall_risk_score, z_membership


def test_z_membership_boundaries():
    assert z_membership(0.0, 1.0, 2.0) == 1.0
    assert z_membership(2.0, 1.0, 2.0) == 0.0


def test_corall_risk_score_si_units():
    score_close = corall_risk_score(0.0, 0.0, 0.0)
    score_far = corall_risk_score(5000.0, 1000.0, 10000.0)
    assert score_close == pytest.approx(1.0)
    assert 0.0 <= score_far <= 1.0
    assert score_close > score_far


def test_corall_tcpa_threshold_is_applied_in_hours():
    # Source threshold: 180 s -> 0.05 h (membership 1); 360 s -> 0.1 h (membership 0).
    risk_3min = corall_risk_score(0.0, 180.0, 0.0)
    risk_6min = corall_risk_score(0.0, 360.0, 0.0)
    assert risk_3min > risk_6min
