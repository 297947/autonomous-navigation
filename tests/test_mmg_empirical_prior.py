from pathlib import Path

import pytest
import yaml

from scripts.estimate_target_mmg_empirical_prior import load_target_geometry_features
from shipnav.ship_model.mmg_empirical_prior import (
    DEFAULT_DATASET,
    EFFECTIVE_DERIVATIVE_COLUMNS,
    PROJECT_ENU_EFFECTIVE_DERIVATIVE_COLUMNS,
    estimate_public_mmg_prior,
    evaluate_project_enu_effective_hull_polynomial,
    load_public_mmg_prior_dataset,
    reconstruct_raw_beta_derivatives,
)

DESIGN_BASIS = Path(
    "data/reference_vessels/target_cargo_1000t_design_basis/design_envelope.yaml"
)


def _target_features():
    return load_target_geometry_features(DESIGN_BASIS)


def test_public_yoshimura_subset_loads_all_twenty_cases_and_effective_terms():
    dataset = load_public_mmg_prior_dataset(DEFAULT_DATASET)

    assert len(dataset.case_ids) == 20
    assert dataset.case_ids[0] == "S1"
    assert dataset.case_ids[-1] == "S20"
    assert "X_beta_r_minus_m_y" in dataset.values
    assert "X_beta_r" not in dataset.values
    assert "Y_r_minus_m_x" in dataset.values
    assert len(EFFECTIVE_DERIVATIVE_COLUMNS) == 16


def test_1000t_working_geometry_is_inside_public_empirical_feature_domain():
    features = _target_features()

    assert features["L_over_B"] == pytest.approx(48.41 / 9.0)
    assert features["B_over_d"] == pytest.approx(3.0)
    assert features["C_B"] == pytest.approx(0.7464097226, abs=1e-9)

    dataset = load_public_mmg_prior_dataset()
    report = estimate_public_mmg_prior(dataset, features)

    assert report["status"] == "in_domain_empirical_prior"
    assert 1 <= report["cross_validation"]["selected_k"] <= 19
    assert len(report["neighbour_selection"]["cases"]) == (
        report["cross_validation"]["selected_k"]
    )
    assert set(report["source_effective_hull_coefficients"]) == set(
        EFFECTIVE_DERIVATIVE_COLUMNS
    )
    assert report["applicability"]["propulsion_architecture"] == (
        "single_propeller_single_rudder_only"
    )
    assert report["applicability"]["shallow_water_coefficients_included"] is False
    assert "source_convention_status" in report["coordinate_transform"]
    assert "requires_source_author_clarification" in report["coordinate_transform"][
        "source_convention_status"
    ]


def test_empirical_prior_preserves_combined_terms_and_separate_interaction_priors():
    dataset = load_public_mmg_prior_dataset()
    report = estimate_public_mmg_prior(dataset, _target_features(), top_k=5)

    coefficients = report["source_effective_hull_coefficients"]
    assert "X_beta_r_minus_m_y" in coefficients
    assert "X_rr_plus_xG_m_y" in coefficients
    assert "Y_r_minus_m_x" in coefficients
    assert "X_beta_r" not in coefficients
    assert "X_rr" not in coefficients
    assert "Y_r" not in coefficients
    assert "a_H" in report["single_screw_single_rudder_interaction_priors"]
    assert "D_p_over_d" in report[
        "auxiliary_geometry_ratio_priors_not_for_automatic_geometry_design"
    ]


def test_combined_yoshimura_terms_reconstruct_raw_beta_derivatives_when_mass_terms_given():
    effective = {
        "X_beta_r_minus_m_y": -0.20,
        "X_rr_plus_xG_m_y": 0.02,
        "Y_r_minus_m_x": 0.05,
        "X_beta_beta": -0.04,
    }

    raw = reconstruct_raw_beta_derivatives(
        effective,
        added_mass_x_prime=0.02,
        added_mass_y_prime=0.15,
        x_G_over_L=0.03,
    )

    assert raw["X_beta_r"] == pytest.approx(-0.05)
    assert raw["X_rr"] == pytest.approx(0.0155)
    assert raw["Y_r"] == pytest.approx(0.07)
    assert raw["X_beta_beta"] == pytest.approx(-0.04)
    assert raw["reconstruction_basis"] == "raw_beta_derivatives"


def test_empirical_prior_marks_extrapolation_outside_source_feature_domain():
    dataset = load_public_mmg_prior_dataset()
    report = estimate_public_mmg_prior(
        dataset,
        {
            "L_over_B": 12.0,
            "B_over_d": 8.0,
            "C_B": 0.95,
        },
        top_k=5,
    )

    assert report["status"] == "extrapolative_empirical_prior"


def test_empirical_prior_rejects_missing_or_nonfinite_target_features():
    dataset = load_public_mmg_prior_dataset()

    with pytest.raises(ValueError, match="missing features"):
        estimate_public_mmg_prior(dataset, {"L_over_B": 5.4})

    with pytest.raises(ValueError, match="must be finite"):
        estimate_public_mmg_prior(
            dataset,
            {"L_over_B": 5.4, "B_over_d": 3.0, "C_B": float("nan")},
        )


def test_committed_target_empirical_prior_summary_matches_recomputed_estimate():
    summary_path = Path(
        "data/reference_vessels/target_cargo_1000t_design_basis/empirical_prior_summary.yaml"
    )
    summary = yaml.safe_load(summary_path.read_text(encoding="utf-8"))
    dataset = load_public_mmg_prior_dataset()
    report = estimate_public_mmg_prior(dataset, _target_features())

    assert summary["status"] == "in_domain_empirical_prior_not_target_identification"
    assert summary["cross_validation"]["selected_k"] == report["cross_validation"]["selected_k"]
    assert summary["nearest_cases"][0]["case_id"] == (
        report["neighbour_selection"]["cases"][0]["case_id"]
    )
    for name, values in summary["source_effective_hull_coefficients"]["values"].items():
        assert values["mean"] == pytest.approx(
            report["source_effective_hull_coefficients"][name]["weighted_mean"],
            abs=1e-8,
        )
    for name, value in summary["project_enu_effective_hull_coefficients"][
        "values"
    ].items():
        assert value == pytest.approx(
            report["project_enu_effective_hull_coefficients"][name]["weighted_mean"],
            abs=1e-8,
        )


def test_yoshimura_source_coefficients_are_transformed_to_project_enu_signs():
    from shipnav.ship_model.mmg_empirical_prior import (
        EFFECTIVE_DERIVATIVE_COLUMNS,
        transform_yoshimura_effective_coefficients_to_project_enu,
    )

    source = {name: 0.1 for name in EFFECTIVE_DERIVATIVE_COLUMNS}
    project = transform_yoshimura_effective_coefficients_to_project_enu(source)

    assert project["X_beta_beta"] == pytest.approx(0.1)
    assert "X_beta_r_minus_m_y" not in project
    assert project["X_beta_r_plus_m_y"] == pytest.approx(-0.1)
    assert project["X_rr_plus_xG_m_y"] == pytest.approx(0.1)
    assert project["Y_beta"] == pytest.approx(-0.1)
    assert project["Y_r_minus_m_x"] == pytest.approx(0.1)
    assert project["Y_beta2_r"] == pytest.approx(0.1)
    assert project["Y_beta_r2"] == pytest.approx(-0.1)
    assert project["N_beta"] == pytest.approx(-0.1)
    assert project["N_r"] == pytest.approx(0.1)
    assert project["N_beta2_r"] == pytest.approx(0.1)
    assert project["N_beta_r2"] == pytest.approx(-0.1)


def test_prior_report_contains_source_and_project_enu_effective_coefficients():
    dataset = load_public_mmg_prior_dataset()
    report = estimate_public_mmg_prior(dataset, _target_features(), top_k=5)

    source = report["source_effective_hull_coefficients"]
    project = report["project_enu_effective_hull_coefficients"]

    assert "X_beta_r_minus_m_y" not in project
    assert project["X_beta_r_plus_m_y"]["weighted_mean"] == pytest.approx(
        -source["X_beta_r_minus_m_y"]["weighted_mean"]
    )
    assert project["Y_beta"]["weighted_mean"] == pytest.approx(
        -source["Y_beta"]["weighted_mean"]
    )
    assert project["Y_beta2_r"]["weighted_mean"] == pytest.approx(
        source["Y_beta2_r"]["weighted_mean"]
    )
    assert project["N_beta_r2"]["neighbor_min"] <= (
        project["N_beta_r2"]["neighbor_max"]
    )


def test_project_enu_effective_hull_polynomial_evaluator():
    coefficients = {name: 1.0 for name in PROJECT_ENU_EFFECTIVE_DERIVATIVE_COLUMNS}
    result = evaluate_project_enu_effective_hull_polynomial(
        beta_rad=0.1,
        r_prime=0.2,
        coefficients=coefficients,
    )

    assert result["x_effective_polynomial_prime"] == pytest.approx(
        0.1**2 + 0.1 * 0.2 + 0.2**2 + 0.1**4
    )
    assert result["y_effective_polynomial_prime"] == pytest.approx(
        0.1 + 0.2 + 0.1**3 + 0.1**2 * 0.2 + 0.1 * 0.2**2 + 0.2**3
    )
    assert result["n_effective_polynomial_prime"] == pytest.approx(
        0.1 + 0.2 + 0.1**3 + 0.1**2 * 0.2 + 0.1 * 0.2**2 + 0.2**3
    )
