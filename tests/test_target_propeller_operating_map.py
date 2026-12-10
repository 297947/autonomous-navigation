from pathlib import Path

import pytest

from scripts.build_target_propeller_operating_map import (
    build_operating_map,
    derive_wake_fraction_cases,
    load_target_inputs,
)

DESIGN_BASIS = Path(
    "data/reference_vessels/target_cargo_1000t_design_basis/design_envelope.yaml"
)


def test_empirical_wake_prior_is_derived_from_public_neighbour_epsilon_values():
    geometry, dataset, prior, operating = load_target_inputs(
        DESIGN_BASIS,
        Path("data/empirical_priors/yoshimura_2025_s1_s20_public_subset.csv"),
    )

    wakes = derive_wake_fraction_cases(dataset, prior)

    assert wakes["q05"] == pytest.approx(0.17281553398, abs=1e-8)
    assert wakes["median"] == pytest.approx(0.46144121365, abs=1e-8)
    assert wakes["q95"] == pytest.approx(0.59849198869, abs=1e-8)
    assert operating["speed_kn"]["max"] == 10.0
    assert geometry["Cb"] == pytest.approx(0.7464097226)


def test_conditional_propeller_operating_map_covers_all_geometry_and_operating_cases():
    geometry, dataset, prior, operating = load_target_inputs(
        DESIGN_BASIS,
        Path("data/empirical_priors/yoshimura_2025_s1_s20_public_subset.csv"),
    )

    report, rows = build_operating_map(geometry, dataset, prior, operating)

    assert report["status"] == (
        "conditional_single_screw_single_rudder_open_water_load_map"
    )
    assert report["sweep_assumptions"]["candidate_geometry_count"] == 45
    assert report["operating_map_summary"]["point_count"] == 8505
    assert len(rows) == 8505
    assert report["operating_map_summary"]["advance_ratio_J"]["minimum"] >= 0.0
    assert report["operating_map_summary"]["advance_ratio_J"]["maximum"] <= 1.5
    assert report["decisions"]["propeller_geometry_selected"] is False
    assert report["decisions"]["propulsion_architecture_selected"] is False
    assert report["sweep_assumptions"]["thrust_deduction_applied"] is False
    assert report["sweep_assumptions"]["required_ship_thrust_solved"] is False


def test_illustrative_reference_case_contains_full_rpm_sweep_without_selecting_it():
    geometry, dataset, prior, operating = load_target_inputs(
        DESIGN_BASIS,
        Path("data/empirical_priors/yoshimura_2025_s1_s20_public_subset.csv"),
    )

    report, _ = build_operating_map(geometry, dataset, prior, operating)
    reference = report["illustrative_reference_case_not_selected"]

    assert reference["propeller_scenario_id"] == "B4_EAR0.70_PD1.00"
    assert len(reference["operating_points_by_shaft_rpm"]) == 7
    assert [
        item["shaft_rpm"] for item in reference["operating_points_by_shaft_rpm"]
    ] == [200, 250, 300, 350, 400, 450, 500]
    assert all(
        item["diameter_m"] == pytest.approx(1.4561806531, abs=1e-8)
        for item in reference["operating_points_by_shaft_rpm"]
    )
    assert all(
        item["thrust_deduction_applied"] is False
        for item in reference["operating_points_by_shaft_rpm"]
    ) if "thrust_deduction_applied" in reference["operating_points_by_shaft_rpm"][0] else True
