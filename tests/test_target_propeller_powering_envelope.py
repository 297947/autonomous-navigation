from pathlib import Path

import pytest

from scripts.build_target_propeller_powering_envelope import (
    JICA_NEAR_1000_DWT_ENGINE_POWER_REFERENCE_W,
    JICA_NEAR_1000_DWT_SPEEDS_MPS,
    TARGET_POWERING_SPEED_GRID_MPS,
    build_report,
)
from scripts.build_target_holtrop_resistance_envelope import load_target_geometry
from shipnav.ship_model.mmg_empirical_prior import load_public_mmg_prior_dataset

DESIGN_BASIS = Path(
    "data/reference_vessels/target_cargo_1000t_design_basis/design_envelope.yaml"
)


def test_target_powering_envelope_combines_resistance_propeller_wake_and_thrust_priors():
    geometry = load_target_geometry(DESIGN_BASIS)
    dataset = load_public_mmg_prior_dataset()

    report = build_report(
        geometry,
        dataset,
        speeds_mps=(3.0, 4.0),
    )

    assert report["status"] == (
        "conditional_single_screw_fixed_pitch_powering_envelope_not_target_selection"
    )
    assert report["propeller_grid"]["candidate_count"] == 45
    assert len(report["resistance_scenarios_used"]) == 3
    assert report["candidate_operating_points_per_speed"] == 1215
    assert len(report["speed_summaries"]) == 2
    assert report["decisions"]["target_propeller_selected"] is False
    assert report["decisions"]["target_propulsion_architecture_confirmed"] is False

    for summary in report["speed_summaries"]:
        assert summary["candidate_count"] == 1215
        assert (
            summary["solved_count"] + summary["no_solution_count"]
            == summary["candidate_count"]
        )
        assert 0.0 <= summary["feasible_fraction"] <= 1.0
        if summary["solved_count"]:
            assert summary["shaft_power_w"]["minimum"] > 0.0
            assert summary["shaft_rpm"]["minimum"] > 0.0
            assert summary["maximum_power_balance_relative_error"] < 1e-7
            bracket = summary["power_vs_jica_reference_bracket"]
            assert (
                bracket["below_low_count"]
                + bracket["within_bracket_count"]
                + bracket["above_high_count"]
                == summary["solved_count"]
            )


def test_near_1000_dwt_jica_speed_and_power_references_are_included_in_powering_grid():
    assert set(JICA_NEAR_1000_DWT_SPEEDS_MPS).issubset(
        set(TARGET_POWERING_SPEED_GRID_MPS)
    )
    assert JICA_NEAR_1000_DWT_ENGINE_POWER_REFERENCE_W[0] == 408 * 735.49875
    assert JICA_NEAR_1000_DWT_ENGINE_POWER_REFERENCE_W[1] == 450 * 735.49875

    geometry = load_target_geometry(DESIGN_BASIS)
    dataset = load_public_mmg_prior_dataset()
    report = build_report(
        geometry,
        dataset,
        speeds_mps=(9.2 * 0.514444, 10.0 * 0.514444),
    )
    summary = report["speed_summaries"][0]
    comparison = summary["power_vs_near_1000_dwt_operating_reference_band"]

    assert summary["speed_kn"] == pytest.approx(9.2)
    assert comparison["reference_low_w"] == 408 * 735.49875
    assert comparison["reference_high_w"] == 450 * 735.49875
    assert (
        comparison["below_low_count"]
        + comparison["within_bracket_count"]
        + comparison["above_high_count"]
        == summary["solved_count"]
    )
