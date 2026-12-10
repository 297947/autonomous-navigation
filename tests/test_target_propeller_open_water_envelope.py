from pathlib import Path

import pytest

from scripts.build_target_propeller_open_water_envelope import build_report, load_target_geometry
from shipnav.ship_model.mmg_empirical_prior import (
    DEFAULT_DATASET,
    load_public_mmg_prior_dataset,
)
from shipnav.ship_model.wageningen_b_series import (
    WageningenBSeriesGeometry,
    evaluate_ittc_1978_propeller_correction,
)

DESIGN_BASIS = Path(
    "data/reference_vessels/target_cargo_1000t_design_basis/design_envelope.yaml"
)


def test_target_propeller_envelope_has_36_unselected_b_series_candidates():
    geometry = load_target_geometry(DESIGN_BASIS)
    dataset = load_public_mmg_prior_dataset(DEFAULT_DATASET)

    report = build_report(geometry, dataset)

    assert report["scenario_count"] == 45
    assert len(report["scenarios"]) == 45
    assert report["decisions"]["propulsion_architecture_selected"] is False
    assert report["decisions"]["propeller_geometry_selected"] is False
    assert report["decisions"]["target_open_water_curve_authorized_for_final_simulation"] is False


def test_target_propeller_diameter_uses_neighbour_prior_as_a_range_not_a_fixed_value():
    geometry = load_target_geometry(DESIGN_BASIS)
    report = build_report(geometry, load_public_mmg_prior_dataset())

    diameter = report["propeller_diameter_prior"]["diameter_m"]

    assert diameter["central"] == pytest.approx(0.4853935563 * 3.0)
    assert diameter["minimum"] == pytest.approx(0.412 * 3.0)
    assert diameter["maximum"] == pytest.approx(0.527 * 3.0)
    assert diameter["minimum"] < diameter["central"] < diameter["maximum"]


def test_b4_70_pd1_reference_curve_is_full_scale_corrected_and_still_unselected():
    report = build_report(
        load_target_geometry(DESIGN_BASIS),
        load_public_mmg_prior_dataset(),
    )
    reference = report["illustrative_reference_case_not_selected"]

    assert reference["scenario_id"] == "B4_EAR0.70_PD1.00"
    assert reference["full_scale_ittc78_curve"]["curve_id"].endswith(
        "ITTC78_D1.456_kp3e-05"
    )
    assert reference["model_reference_curve"]["curve_id"].endswith("Re2e6")
    assert len(reference["full_scale_open_water_samples_at_central_diameter"]) == 9
    assert reference["diameter_prior_m"]["minimum"] < (
        reference["diameter_prior_m"]["central"]
    )


def test_all_scenarios_keep_the_exact_cubic_open_water_coefficients():
    report = build_report(
        load_target_geometry(DESIGN_BASIS),
        load_public_mmg_prior_dataset(),
    )

    for scenario in report["scenarios"]:
        model_curve = scenario["model_reference_curve"]
        full_curve = scenario["full_scale_ittc78_curve"]
        assert len(model_curve["kt_coefficients_ascending_J_power"]) == 4
        assert len(model_curve["kq_coefficients_ascending_J_power"]) == 4
        assert len(full_curve["kt_coefficients_ascending_J_power"]) == 4
        assert len(full_curve["kq_coefficients_ascending_J_power"]) == 4
        geometry = WageningenBSeriesGeometry(
            blade_count=scenario["propeller_geometry"]["blade_count"],
            pitch_diameter_ratio=scenario["propeller_geometry"][
                "pitch_diameter_ratio"
            ],
            expanded_area_ratio=scenario["propeller_geometry"][
                "expanded_area_ratio"
            ],
        )
        correction = evaluate_ittc_1978_propeller_correction(
            geometry,
            diameter_m=scenario["diameter_prior_m"]["central"],
        )
        assert full_curve["kt_coefficients_ascending_J_power"][0] == pytest.approx(
            model_curve["kt_coefficients_ascending_J_power"][0]
            + correction.delta_kt
        )
        assert full_curve["kq_coefficients_ascending_J_power"][0] == pytest.approx(
            model_curve["kq_coefficients_ascending_J_power"][0]
            + correction.delta_kq
        )
