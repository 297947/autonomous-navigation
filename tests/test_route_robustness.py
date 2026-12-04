import pytest

from scripts.run_mmg_route_robustness import _filter_scenarios, _parse_candidate_ids

from shipnav.experiments.route_robustness import (
    CONTROLLER_PROFILES,
    RouteRobustnessScenario,
    build_route_robustness_scenarios,
)


def test_default_route_robustness_matrix_is_deterministic_and_one_factor_at_a_time():
    scenarios = build_route_robustness_scenarios(
        base_speed_mps=3.568,
        speed_values_mps=[2.8, 3.568, 4.2],
        heading_offsets_deg=[-15.0, -10.0, 0.0, 10.0, 15.0],
        controller_profile_names=[
            "baseline",
            "low_heading_gain",
            "high_heading_gain",
            "high_yaw_damping",
        ],
    )
    assert len(scenarios) == 10
    assert scenarios[0].scenario_id == "nominal"
    assert len({scenario.scenario_id for scenario in scenarios}) == len(scenarios)
    assert [scenario.scenario_id for scenario in scenarios] == [
        "nominal",
        "speed_2p8",
        "speed_4p2",
        "heading_m15",
        "heading_m10",
        "heading_p10",
        "heading_p15",
        "controller_low_heading_gain",
        "controller_high_heading_gain",
        "controller_high_yaw_damping",
    ]
    assert scenarios[0].speed_mps == pytest.approx(3.568)
    assert scenarios[1].speed_mps == pytest.approx(2.8)
    assert scenarios[3].initial_heading_offset_deg == pytest.approx(-15.0)
    assert scenarios[6].initial_heading_offset_deg == pytest.approx(15.0)
    assert scenarios[7].heading_kp == pytest.approx(0.6)
    assert scenarios[9].yaw_rate_kd == pytest.approx(2.0)


def test_robustness_matrix_deduplicates_nominal_speed_heading_and_controller():
    scenarios = build_route_robustness_scenarios(
        base_speed_mps=3.568,
        speed_values_mps=[3.568, 3.568],
        heading_offsets_deg=[0.0, -0.0],
        controller_profile_names=["baseline", "baseline"],
    )
    assert len(scenarios) == 1
    assert scenarios[0].scenario_id == "nominal"


@pytest.mark.parametrize(
    "kwargs",
    [
        {"base_speed_mps": 0.0, "speed_values_mps": [], "heading_offsets_deg": [], "controller_profile_names": []},
        {"base_speed_mps": 3.568, "speed_values_mps": [float("nan")], "heading_offsets_deg": [], "controller_profile_names": []},
        {"base_speed_mps": 3.568, "speed_values_mps": [], "heading_offsets_deg": [181.0], "controller_profile_names": []},
        {"base_speed_mps": 3.568, "speed_values_mps": [], "heading_offsets_deg": [], "controller_profile_names": ["not_a_profile"]},
    ],
)
def test_robustness_matrix_rejects_invalid_sweep_values(kwargs):
    with pytest.raises(ValueError):
        build_route_robustness_scenarios(**kwargs)


def test_route_robustness_scenario_rejects_invalid_gain_and_identifier():
    with pytest.raises(ValueError, match="controller gains"):
        RouteRobustnessScenario(
            scenario_id="bad_gain",
            scenario_type="controller",
            speed_mps=3.5,
            initial_heading_offset_deg=0.0,
            heading_kp=-0.1,
            yaw_rate_kd=1.5,
        )
    with pytest.raises(ValueError, match="identifier"):
        RouteRobustnessScenario(
            scenario_id="../bad",
            scenario_type="nominal",
            speed_mps=3.5,
            initial_heading_offset_deg=0.0,
            heading_kp=0.8,
            yaw_rate_kd=1.5,
        )


def test_controller_profile_catalog_matches_nominal_controller_defaults():
    assert CONTROLLER_PROFILES["baseline"] == pytest.approx((0.8, 1.5))


def test_route_robustness_boundary_refinement_matrix_is_eight_deterministic_cases():
    scenarios = build_route_robustness_scenarios(
        base_speed_mps=3.568,
        speed_values_mps=[3.568],
        heading_offsets_deg=[-5.0, -7.5, -12.5, -15.0],
        controller_profile_names=[
            "baseline",
            "heading_kp_065",
            "heading_kp_070",
            "heading_kp_075",
        ],
    )
    assert [scenario.scenario_id for scenario in scenarios] == [
        "nominal",
        "heading_m5",
        "heading_m7p5",
        "heading_m12p5",
        "heading_m15",
        "controller_heading_kp_065",
        "controller_heading_kp_070",
        "controller_heading_kp_075",
    ]
    assert [scenario.heading_kp for scenario in scenarios[-3:]] == pytest.approx(
        [0.65, 0.70, 0.75]
    )
    assert all(scenario.speed_mps == pytest.approx(3.568) for scenario in scenarios)
    assert len({scenario.scenario_id for scenario in scenarios}) == 8


def test_route_robustness_fine_boundary_matrix_has_nine_conditions():
    scenarios = build_route_robustness_scenarios(
        base_speed_mps=3.568,
        speed_values_mps=[3.568],
        heading_offsets_deg=[-13.0, -13.5, -14.0, -14.5],
        controller_profile_names=[
            "baseline",
            "heading_kp_068",
            "heading_kp_069",
            "heading_kp_078",
            "heading_kp_079",
        ],
    )
    assert len(scenarios) == 9
    assert [scenario.scenario_id for scenario in scenarios] == [
        "nominal",
        "heading_m13",
        "heading_m13p5",
        "heading_m14",
        "heading_m14p5",
        "controller_heading_kp_068",
        "controller_heading_kp_069",
        "controller_heading_kp_078",
        "controller_heading_kp_079",
    ]


def test_robustness_runner_accepts_explicit_candidate_ids_for_targeted_reuse():
    assert _parse_candidate_ids("13") == [13]
    assert _parse_candidate_ids("11,13") == [11, 13]


@pytest.mark.parametrize("value", ["", "0", "-1", "13,13", "x"])
def test_robustness_runner_rejects_invalid_candidate_id_selection(value):
    from argparse import ArgumentTypeError

    with pytest.raises(ArgumentTypeError):
        _parse_candidate_ids(value)


def test_robustness_runner_can_exclude_a_repeated_nominal_configuration():
    scenarios = build_route_robustness_scenarios(
        base_speed_mps=3.568,
        speed_values_mps=[3.568],
        heading_offsets_deg=[-13.0, -13.5, -14.0, -14.5],
        controller_profile_names=[
            "baseline",
            "heading_kp_068",
            "heading_kp_069",
            "heading_kp_078",
            "heading_kp_079",
        ],
    )
    selected = _filter_scenarios(scenarios, {"nominal"})
    assert len(scenarios) == 9
    assert len(selected) == 8
    assert "nominal" not in {scenario.scenario_id for scenario in selected}


def test_robustness_runner_rejects_unknown_excluded_scenario():
    scenarios = build_route_robustness_scenarios(
        base_speed_mps=3.568,
        speed_values_mps=[3.568],
        heading_offsets_deg=[0.0],
        controller_profile_names=["baseline"],
    )
    with pytest.raises(ValueError, match="unknown scenario"):
        _filter_scenarios(scenarios, {"not_a_scenario"})
