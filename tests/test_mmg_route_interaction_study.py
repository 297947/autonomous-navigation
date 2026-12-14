import argparse

import pytest

from scripts.run_mmg_route_interaction_study import (
    _build_interaction_combinations,
    _parse_float_list,
    _parse_int_list,
    _summarize_by_candidate,
    _parse_interaction_pairs,
)


def test_default_interaction_matrix_contains_16_new_heading_gain_pairs():
    headings = _parse_float_list(
        "-12.5,-13.5,-14,-14.5", argument_name="--heading-offsets-deg"
    )
    gains = _parse_float_list(
        "0.68,0.69,0.78,0.79", argument_name="--heading-kp-values"
    )
    combinations = _build_interaction_combinations(headings, gains)

    assert len(combinations) == 16
    assert len({item[2] for item in combinations}) == 16
    assert all(heading != 0.0 for heading, _kp, _name in combinations)
    assert all(kp != 0.8 for _heading, kp, _name in combinations)


def test_interaction_matrix_rejects_repeated_ofat_axes():
    with pytest.raises(ValueError, match="zero-heading"):
        _build_interaction_combinations([-12.5, 0.0], [0.68])
    with pytest.raises(ValueError, match="baseline-Kp"):
        _build_interaction_combinations([-12.5], [0.68, 0.8])


def test_candidate_summary_keeps_cross_track_and_geometry_failures_separate():
    rows = []
    for index in range(16):
        rows.append(
            {
                "candidate_id": 2,
                "scenario_id": f"case_{index}",
                "feasible": index not in {2, 5, 8},
                "failure_reason": "cross_track_limit_exceeded" if index in {2, 5} else (
                    "trajectory_left_buffered_safe_water" if index == 8 else ""
                ),
                "max_cross_track_m": 76.0 if index in {2, 5} else 70.0,
                "min_signed_buffer_clearance_m": -0.2 if index == 8 else 5.0,
                "max_outside_excursion_depth_m": 0.2 if index == 8 else 0.0,
                "total_unsafe_segment_length_m": 0.4 if index == 8 else 0.0,
                "unsafe_segment_count": 1 if index == 8 else 0,
                "unsafe_duration_s": 0.1 if index == 8 else 0.0,
            }
        )
    summary = _summarize_by_candidate(rows, [2], cross_track_limit_m=75.0)[0]

    assert summary["scenario_count"] == 16
    assert summary["feasible_count"] == 13
    assert summary["pass_rate"] == pytest.approx(13 / 16)
    assert summary["cross_track_limit_exceeded_scenarios"] == '["case_2", "case_5"]'
    assert summary["maximum_outside_excursion_depth_m"] == pytest.approx(0.2)
    assert summary["total_unsafe_segment_length_m"] == pytest.approx(0.4)
    assert summary["unsafe_duration_s"] == pytest.approx(0.1)


def test_candidate_id_parser_rejects_duplicate_ids():
    assert _parse_int_list("2,3", argument_name="--candidate-ids") == [2, 3]
    with pytest.raises(argparse.ArgumentTypeError):
        _parse_int_list("2,2", argument_name="--candidate-ids")


def test_sparse_interaction_pairs_create_only_the_requested_six_simulations():
    pairs = _parse_interaction_pairs("-12.5:0.785,-12.75:0.79,-13.0:0.79")
    assert [(heading, kp) for heading, kp, _ in pairs] == [
        (-12.5, 0.785),
        (-12.75, 0.79),
        (-13.0, 0.79),
    ]
    assert len(pairs) == 3
    assert len({scenario_id for _, _, scenario_id in pairs}) == 3
    # Two candidates per explicit pair = six new pstep simulations.
    assert len(pairs) * 2 == 6


def test_sparse_interaction_pairs_do_not_repeat_the_previous_32_case_matrix():
    previous = {
        (heading, kp)
        for heading in (-12.5, -13.5, -14.0, -14.5)
        for kp in (0.68, 0.69, 0.78, 0.79)
    }
    new = {
        (heading, kp)
        for heading, kp, _ in _parse_interaction_pairs(
            "-12.5:0.785,-12.75:0.79,-13.0:0.79"
        )
    }
    assert new.isdisjoint(previous)
    assert len(new) == 3


@pytest.mark.parametrize(
    "value, message",
    [
        ("0:0.785", "zero-heading"),
        ("-12.5:0.8", "baseline-Kp"),
        ("-12.5:-0.1", "valid heading/Kp bounds"),
        ("-12.5:0.785,-12.5:0.785", "duplicate"),
        ("-12.5", "expected heading_deg:Kp"),
    ],
)
def test_sparse_interaction_pairs_reject_invalid_or_repeated_entries(value, message):
    with pytest.raises(argparse.ArgumentTypeError, match=message):
        _parse_interaction_pairs(value)
