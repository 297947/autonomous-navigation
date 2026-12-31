"""Actuator saturation, P5.14 comparison and fail-closed replay."""

from math import exp, radians
from types import SimpleNamespace

import numpy as np
import pytest

pytest.importorskip("casadi")
from scripts.run_p652_rolling import SAT, independent  # noqa: E402
from shipnav.ship_model.servo_mmg import _slew  # noqa: E402


def test_slew_and_release():
    limits = SimpleNamespace(rudder_rate_radps=radians(2.5), shaft_rate_rps2=0.2)
    start = np.array([0.0, 2.5])
    cmd = np.array([radians(6.25), 1.5])
    values = np.array([_slew(start, cmd, t, SAT, limits, False) for t in np.linspace(0, 1, 101)])
    assert values[50, 0] == pytest.approx(radians(1.25))
    assert values[-1, 0] == pytest.approx(radians(6.25 - 5 * exp(-0.25)))
    assert np.max(np.abs(np.diff(values[:, 0]))) * 100 <= limits.rudder_rate_radps + 1e-12
    assert np.max(np.abs(np.diff(values[:, 1]))) * 100 <= 0.2 + 1e-12


def test_strict_reserve_veto():
    row = independent("steady", rolling_response=SAT)
    assert row["status"] == "review_halt" and row["end_s"] == 0
    assert tuple(row["active"]) == ("B",)
    assert any(reason == "below seed reserve" for _, reason in row["servo"][0]["rejected"])


def test_unexpected_turn_keeps_monitor():
    row = independent("outside", rolling_response=SAT, require_seed_reserve=False)
    assert row["reason"] == "target_heading_bound_exceeded"
    assert row["end_s"] == 34 and tuple(row["active"]) == ("B",)
    assert row["release_s"] is None
    assert all(c["min_gap_m"] > 0 for c in row["servo"])
