import pytest

from shipnav.local_planner.cpa import calculate_cpa


def test_head_on_relative_motion_has_zero_dcpa():
    result = calculate_cpa(
        own_position_m=(0.0, 0.0),
        own_velocity_mps=(5.0, 0.0),
        target_position_m=(100.0, 0.0),
        target_velocity_mps=(-5.0, 0.0),
    )
    assert result.tcpa_s == pytest.approx(10.0)
    assert result.dcpa_m == pytest.approx(0.0)


def test_parallel_course_keeps_current_separation():
    result = calculate_cpa(
        own_position_m=(0.0, 0.0),
        own_velocity_mps=(5.0, 0.0),
        target_position_m=(0.0, 100.0),
        target_velocity_mps=(5.0, 0.0),
    )
    assert result.tcpa_s == pytest.approx(0.0)
    assert result.dcpa_m == pytest.approx(100.0)
