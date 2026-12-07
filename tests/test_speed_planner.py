import math

import pytest

from shipnav.speed_planner import (
    InfeasibleSpeedProfileError,
    SpeedConstraints,
    build_node_speed_profile,
    build_route_segments,
    estimate_relative_energy_proxy,
    estimate_route_eta,
    estimate_segment_eta,
    optimize_route_speed,
)


def test_route_segmenter_computes_metric_length_and_corner_curvature():
    segments = build_route_segments(
        [(0.0, 0.0), (100.0, 0.0), (100.0, 100.0)]
    )
    assert len(segments) == 2
    assert [segment.length_m for segment in segments] == pytest.approx([100.0, 100.0])
    assert segments[0].turn_angle_end_rad == pytest.approx(math.pi / 2)
    assert segments[1].turn_angle_start_rad == pytest.approx(math.pi / 2)
    expected_curvature = (math.pi / 2) / 100.0
    assert segments[0].curvature_end_per_m == pytest.approx(expected_curvature)
    assert segments[1].curvature_start_per_m == pytest.approx(expected_curvature)


@pytest.mark.parametrize(
    "route",
    [
        [],
        [(0.0, 0.0)],
        [(0.0, 0.0), (0.0, 0.0)],
        [(0.0, 0.0), (math.inf, 1.0)],
    ],
)
def test_route_segmenter_rejects_invalid_routes(route):
    with pytest.raises(ValueError):
        build_route_segments(route)


def test_route_segmenter_rejects_invalid_turn_length():
    with pytest.raises(ValueError, match="minimum_turn_length"):
        build_route_segments([(0.0, 0.0), (10.0, 0.0)], minimum_turn_length_m=0.0)


def test_curvature_speed_caps_respect_lateral_acceleration_and_yaw_rate():
    segments = build_route_segments([(0.0, 0.0), (100.0, 0.0), (100.0, 100.0)])
    constraints = SpeedConstraints(
        start_speed_mps=3.568,
        terminal_speed_mps=0.0,
        max_lateral_accel_mps2=0.25,
        max_yaw_rate_radps=0.05,
    )
    profile = build_node_speed_profile(segments, constraints)
    corner_speed = profile.node_speeds_mps[1]
    assert corner_speed == pytest.approx(0.05 / ((math.pi / 2) / 100.0))
    assert profile.max_lateral_accel_proxy_mps2 <= 0.25 + 1e-9
    assert profile.max_yaw_rate_proxy_radps <= 0.05 + 1e-9


def test_forward_and_backward_passes_enforce_acceleration_and_deceleration():
    route = [(0.0, 0.0), (100.0, 0.0), (200.0, 0.0), (300.0, 0.0)]
    segments = build_route_segments(route)
    constraints = SpeedConstraints(
        start_speed_mps=2.0,
        terminal_speed_mps=0.0,
        max_accel_mps2=0.05,
        max_decel_mps2=0.10,
    )
    profile = build_node_speed_profile(segments, constraints)
    speeds = profile.node_speeds_mps
    for index, segment in enumerate(segments):
        delta_v_squared = speeds[index + 1] ** 2 - speeds[index] ** 2
        assert delta_v_squared <= 2.0 * constraints.max_accel_mps2 * segment.length_m + 1e-8
        assert -delta_v_squared <= 2.0 * constraints.max_decel_mps2 * segment.length_m + 1e-8


def test_speed_profile_rejects_unreachable_terminal_stop():
    segments = build_route_segments([(0.0, 0.0), (10.0, 0.0)])
    constraints = SpeedConstraints(
        start_speed_mps=3.568,
        terminal_speed_mps=0.0,
        max_decel_mps2=0.05,
    )
    with pytest.raises(InfeasibleSpeedProfileError, match="cannot decelerate"):
        build_node_speed_profile(segments, constraints)


def test_speed_profile_rejects_turning_constraint_below_minimum_speed():
    segments = build_route_segments(
        [(0.0, 0.0), (10.0, 0.0), (10.0, 10.0)],
        minimum_turn_length_m=5.0,
    )
    constraints = SpeedConstraints(
        min_speed_mps=1.0,
        max_speed_mps=5.5,
        start_speed_mps=2.0,
        terminal_speed_mps=0.0,
        max_yaw_rate_radps=0.005,
        max_lateral_accel_mps2=0.01,
    )
    with pytest.raises(InfeasibleSpeedProfileError):
        build_node_speed_profile(segments, constraints)


def test_segment_eta_uses_mean_boundary_speed():
    assert estimate_segment_eta(100.0, 2.0, 4.0) == pytest.approx(100.0 / 3.0)
    with pytest.raises(ValueError, match="mean speed"):
        estimate_segment_eta(10.0, 0.0, 0.0)


def test_route_eta_and_relative_energy_proxy_are_finite_and_ordered():
    segments = build_route_segments([(0.0, 0.0), (100.0, 0.0), (200.0, 0.0)])
    fast_speeds = (3.568, 3.5, 0.0)
    slow_speeds = (3.568, 2.5, 0.0)
    fast_eta, fast_segment_eta = estimate_route_eta(segments, fast_speeds)
    slow_eta, _ = estimate_route_eta(segments, slow_speeds)
    fast_energy = estimate_relative_energy_proxy(
        segments, fast_speeds, reference_speed_mps=3.568
    )
    slow_energy = estimate_relative_energy_proxy(
        segments, slow_speeds, reference_speed_mps=3.568
    )
    assert len(fast_segment_eta) == 2
    assert fast_eta < slow_eta
    assert fast_energy > slow_energy


def test_optimizer_selects_time_and_energy_preferences_without_dropping_constraints():
    route = [
        (0.0, 0.0),
        (100.0, 0.0),
        (200.0, 0.0),
        (300.0, 0.0),
        (400.0, 0.0),
        (500.0, 0.0),
    ]
    constraints = SpeedConstraints(
        start_speed_mps=2.0,
        terminal_speed_mps=0.0,
        max_speed_mps=5.5,
    )
    time_plan = optimize_route_speed(route, objective="time", constraints=constraints)
    energy_plan = optimize_route_speed(route, objective="energy", constraints=constraints)
    balanced_plan = optimize_route_speed(route, objective="balanced", constraints=constraints)

    assert time_plan.selected.speed_scale == 1.0
    assert energy_plan.selected.speed_scale == 0.7
    assert time_plan.selected.eta_s < energy_plan.selected.eta_s
    assert time_plan.selected.relative_energy_proxy_m > energy_plan.selected.relative_energy_proxy_m
    assert balanced_plan.selected in balanced_plan.feasible_candidates
    assert balanced_plan.selected.speed_scale == 0.8
    assert balanced_plan.selected.eta_s < energy_plan.selected.eta_s
    assert balanced_plan.selected.relative_energy_proxy_m > energy_plan.selected.relative_energy_proxy_m
    assert all(
        candidate.node_speed_profile.max_yaw_rate_proxy_radps
        <= constraints.max_yaw_rate_radps + 1e-9
        for candidate in balanced_plan.feasible_candidates
    )


def test_optimizer_rejects_unknown_objective_and_invalid_speed_scales():
    route = [(0.0, 0.0), (100.0, 0.0)]
    with pytest.raises(ValueError, match="objective"):
        optimize_route_speed(route, objective="fuel")
    with pytest.raises(ValueError, match="speed_scales"):
        optimize_route_speed(route, speed_scales=[1.0, 0.0])


def test_optimizer_reports_no_feasible_speed_scale():
    route = [(0.0, 0.0), (10.0, 0.0)]
    constraints = SpeedConstraints(
        start_speed_mps=3.568,
        terminal_speed_mps=0.0,
        max_decel_mps2=0.05,
    )
    with pytest.raises(InfeasibleSpeedProfileError, match="no tested speed scale"):
        optimize_route_speed(route, constraints=constraints)


def test_route_segmenter_uses_supplied_analytic_curvature_profile():
    segments = build_route_segments(
        [(0.0, 0.0), (2.0, 0.0), (4.0, 0.0)],
        curvature_profile_per_m=(0.0, 0.004, -0.004),
    )

    assert segments[0].curvature_start_per_m == pytest.approx(0.0)
    assert segments[0].curvature_end_per_m == pytest.approx(0.004)
    assert segments[1].curvature_start_per_m == pytest.approx(0.004)
    assert segments[1].curvature_end_per_m == pytest.approx(0.004)
    assert max(segment.curvature_proxy_per_m for segment in segments) == pytest.approx(0.004)


def test_route_segmenter_rejects_invalid_analytic_curvature_profile():
    route = [(0.0, 0.0), (2.0, 0.0), (4.0, 0.0)]
    with pytest.raises(ValueError, match="one value per route point"):
        build_route_segments(route, curvature_profile_per_m=(0.0, 0.004))
    with pytest.raises(ValueError, match="must be finite"):
        build_route_segments(
            route,
            curvature_profile_per_m=(0.0, math.inf, 0.0),
        )


def test_optimizer_enforces_speed_caps_from_analytic_curvature_profile():
    route = [
        (0.0, 0.0),
        (100.0, 0.0),
        (200.0, 0.0),
        (300.0, 0.0),
    ]
    constraints = SpeedConstraints(
        min_speed_mps=1.0,
        max_speed_mps=5.5,
        start_speed_mps=2.0,
        terminal_speed_mps=0.0,
        max_lateral_accel_mps2=0.25,
        max_yaw_rate_radps=0.05,
    )
    result = optimize_route_speed(
        route,
        objective="time",
        constraints=constraints,
        speed_scales=(1.0,),
        curvature_profile_per_m=(0.0, 0.02, 0.02, 0.0),
    )

    assert result.segments[0].curvature_end_per_m == pytest.approx(0.02)
    assert result.selected.node_speed_profile.node_speeds_mps[1] <= 2.5 + 1e-9
    assert result.selected.node_speed_profile.node_speeds_mps[2] <= 2.5 + 1e-9
    assert result.selected.node_speed_profile.max_yaw_rate_proxy_radps <= 0.05 + 1e-9
    assert result.selected.node_speed_profile.max_lateral_accel_proxy_mps2 <= 0.25 + 1e-9
