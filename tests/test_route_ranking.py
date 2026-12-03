import pytest

from shipnav.experiments.route_ranking import (
    RouteCandidateMetrics,
    dominates,
    pareto_fronts,
    rank_route_candidates,
)


def candidate(
    candidate_id,
    *,
    eta=600.0,
    energy=4000.0,
    robustness=0.9,
    cross_track=50.0,
    unsafe=0.0,
    clearance=20.0,
    graph_cost=3000.0,
):
    return RouteCandidateMetrics(
        candidate_id=candidate_id,
        eta_s=eta,
        relative_energy_proxy_m=energy,
        robustness_pass_rate=robustness,
        max_cross_track_m=cross_track,
        max_unsafe_segment_length_m=unsafe,
        graph_search_cost=graph_cost,
        safe_water_clearance_m=clearance if unsafe == 0 else None,
    )


def test_pareto_dominance_requires_no_worse_in_all_objectives():
    better = candidate(1, eta=590, energy=3900, robustness=1.0, cross_track=40, clearance=30)
    worse = candidate(2, eta=600, energy=4000, robustness=0.9, cross_track=50, clearance=20)
    assert dominates(better, worse)
    assert not dominates(worse, better)


def test_tradeoff_candidates_remain_on_same_pareto_front():
    fast = candidate(1, eta=550, energy=4500)
    efficient = candidate(2, eta=650, energy=3500)
    fronts = pareto_fronts([fast, efficient])
    assert fronts == ((1, 2),)


def test_candidate_with_water_excursion_cannot_claim_unsigned_clearance():
    with pytest.raises(ValueError, match="water excursion"):
        RouteCandidateMetrics(
            candidate_id=1,
            eta_s=600,
            relative_energy_proxy_m=4000,
            robustness_pass_rate=0.8,
            max_cross_track_m=70,
            max_unsafe_segment_length_m=0.5,
            graph_search_cost=3000,
            safe_water_clearance_m=10.0,
        )


def test_pareto_fronts_are_deterministic_and_layered():
    candidates = [
        candidate(1, eta=500, energy=5000),
        candidate(2, eta=600, energy=4000),
        candidate(3, eta=700, energy=3000),
        candidate(4, eta=800, energy=6000),
    ]
    assert pareto_fronts(candidates) == ((1, 2, 3), (4,))


def test_ranker_reports_clearance_only_for_routes_without_water_excursion():
    candidates = [
        candidate(1, eta=600, energy=4000, unsafe=0.5, clearance=None),
        candidate(2, eta=610, energy=4100, unsafe=0.0, clearance=45.0),
    ]
    rows = rank_route_candidates(candidates)
    by_id = {row["candidate_id"]: row for row in rows}
    assert by_id[1]["safe_water_clearance_m"] is None
    assert by_id[1]["water_excursion_observed"] is True
    assert by_id[2]["safe_water_clearance_m"] == pytest.approx(45.0)
    assert by_id[2]["water_excursion_observed"] is False


def test_ranker_marks_cross_track_and_robustness_diagnostics():
    rows = rank_route_candidates(
        [
            candidate(1, robustness=0.8, cross_track=76.0),
            candidate(2, robustness=1.0, cross_track=40.0),
        ],
        cross_track_limit_m=75.0,
    )
    by_id = {row["candidate_id"]: row for row in rows}
    assert by_id[1]["cross_track_limit_exceeded"] is True
    assert by_id[1]["has_robustness_failures"] is True
    assert by_id[2]["cross_track_limit_exceeded"] is False
    assert by_id[2]["has_robustness_failures"] is False


def test_ranker_rejects_duplicate_candidate_ids():
    with pytest.raises(ValueError, match="unique"):
        pareto_fronts([candidate(1), candidate(1)])


def test_dominance_rejects_invalid_epsilon():
    with pytest.raises(ValueError, match="epsilon"):
        dominates(candidate(1), candidate(2), epsilon=-1.0)


def test_270_case_excursion_metrics_are_independent_pareto_objectives():
    shallow_short = RouteCandidateMetrics(
        candidate_id=1,
        eta_s=600.0,
        relative_energy_proxy_m=4000.0,
        robustness_pass_rate=0.9,
        max_cross_track_m=50.0,
        max_unsafe_segment_length_m=0.2,
        total_unsafe_segment_length_m=0.5,
        max_outside_excursion_depth_m=0.1,
        unsafe_duration_s=0.2,
        minimum_signed_buffer_clearance_m=-0.1,
        graph_search_cost=3000.0,
    )
    deeper_longer = RouteCandidateMetrics(
        candidate_id=2,
        eta_s=600.0,
        relative_energy_proxy_m=4000.0,
        robustness_pass_rate=0.9,
        max_cross_track_m=50.0,
        max_unsafe_segment_length_m=0.5,
        total_unsafe_segment_length_m=1.5,
        max_outside_excursion_depth_m=0.7,
        unsafe_duration_s=0.8,
        minimum_signed_buffer_clearance_m=-0.7,
        graph_search_cost=3000.0,
    )
    assert dominates(shallow_short, deeper_longer)
    rows = rank_route_candidates([deeper_longer, shallow_short])
    by_id = {row["candidate_id"]: row for row in rows}
    assert by_id[1]["total_unsafe_segment_length_m"] == pytest.approx(0.5)
    assert by_id[2]["max_outside_excursion_depth_m"] == pytest.approx(0.7)
    assert by_id[2]["unsafe_duration_s"] == pytest.approx(0.8)
    assert by_id[2]["minimum_signed_buffer_clearance_m"] == pytest.approx(-0.7)
    assert by_id[2]["safe_water_clearance_m"] is None


def test_candidate_with_any_aggregated_excursion_cannot_claim_clearance():
    with pytest.raises(ValueError, match="water excursion"):
        RouteCandidateMetrics(
            candidate_id=1,
            eta_s=600.0,
            relative_energy_proxy_m=4000.0,
            robustness_pass_rate=0.9,
            max_cross_track_m=50.0,
            max_unsafe_segment_length_m=0.0,
            total_unsafe_segment_length_m=0.2,
            max_outside_excursion_depth_m=0.1,
            unsafe_duration_s=0.1,
            graph_search_cost=3000.0,
            safe_water_clearance_m=10.0,
        )


def test_negative_signed_clearance_alone_marks_water_excursion():
    candidate_with_negative_clearance = RouteCandidateMetrics(
        candidate_id=1,
        eta_s=600.0,
        relative_energy_proxy_m=4000.0,
        robustness_pass_rate=0.9,
        max_cross_track_m=50.0,
        max_unsafe_segment_length_m=0.0,
        graph_search_cost=3000.0,
        minimum_signed_buffer_clearance_m=-0.01,
    )
    row = rank_route_candidates([candidate_with_negative_clearance])[0]
    assert row["water_excursion_observed"] is True
    assert row["safe_water_clearance_m"] is None


def test_negative_signed_clearance_cannot_be_paired_with_positive_safe_clearance():
    with pytest.raises(ValueError, match="water excursion"):
        RouteCandidateMetrics(
            candidate_id=1,
            eta_s=600.0,
            relative_energy_proxy_m=4000.0,
            robustness_pass_rate=0.9,
            max_cross_track_m=50.0,
            max_unsafe_segment_length_m=0.0,
            graph_search_cost=3000.0,
            safe_water_clearance_m=10.0,
            minimum_signed_buffer_clearance_m=-0.01,
        )


def test_hard_acceptance_gates_are_separate_from_pareto_front_membership():
    rows = rank_route_candidates(
        [
            candidate(
                1,
                robustness=25 / 27,
                cross_track=67.9,
                unsafe=0.27784,
                clearance=None,
            ),
            candidate(
                2,
                robustness=22 / 27,
                cross_track=76.914,
                unsafe=0.0,
                clearance=100.0,
            ),
            candidate(
                3,
                robustness=1.0,
                cross_track=74.4,
                unsafe=0.0,
                clearance=1.0,
            ),
        ],
        cross_track_limit_m=75.0,
    )
    by_id = {row["candidate_id"]: row for row in rows}

    assert by_id[1]["hard_gate_accepted"] is False
    assert by_id[1]["hard_gate_failure_reasons"] == (
        "not_all_recorded_conditions_feasible;buffered_safe_water_excursion"
    )
    assert by_id[2]["hard_gate_accepted"] is False
    assert by_id[2]["hard_gate_failure_reasons"] == (
        "not_all_recorded_conditions_feasible;cross_track_limit_exceeded"
    )
    assert by_id[3]["hard_gate_accepted"] is True
    assert by_id[3]["hard_gate_failure_reasons"] == ""
    # Pareto front membership is deliberately not rewritten by hard-gate status.
    assert by_id[3]["pareto_front"] in {1, 2, 3}
