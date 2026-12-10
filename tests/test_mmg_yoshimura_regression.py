import pytest

from shipnav.ship_model.mmg_yoshimura_regression import (
    compare_yoshimura_formula_with_empirical_prior,
    estimate_yoshimura_2025_published_regression,
)


def _estimate(**overrides):
    values = {
        "lpp_m": 48.41,
        "breadth_m": 9.0,
        "draft_m": 3.0,
        "block_coefficient": 0.7464097225837646,
        "vessel_category": "merchant",
    }
    values.update(overrides)
    return estimate_yoshimura_2025_published_regression(**values)


def test_2025_published_even_keel_linear_regression_values_for_working_geometry():
    report = _estimate()

    assert report["status"] == "published_formula_even_keel_prior"
    assert report["input_geometry"]["k_2d_over_L"] == pytest.approx(
        2.0 * 3.0 / 48.41
    )
    assert report["input_geometry"]["CbB_over_L"] == pytest.approx(
        0.7464097225837646 * 9.0 / 48.41
    )
    source = report["source_coordinate_linear_coefficients"]
    project = report["project_enu_linear_coefficients"]

    assert source["Y_beta"] == pytest.approx(0.3750830761, abs=1e-9)
    assert source["Y_r_minus_m_x"] == pytest.approx(0.0527312797, abs=1e-9)
    assert source["N_beta"] == pytest.approx(0.1301384012, abs=1e-9)
    assert source["N_r"] == pytest.approx(-0.0540456929, abs=1e-9)
    assert project["Y_beta"] == pytest.approx(-source["Y_beta"])
    assert project["Y_r_minus_m_x"] == pytest.approx(source["Y_r_minus_m_x"])
    assert project["N_beta"] == pytest.approx(-source["N_beta"])
    assert project["N_r"] == pytest.approx(source["N_r"])


def test_2025_published_merchant_interaction_regressions():
    report = _estimate()
    interactions = report["project_enu_effective_interaction_coefficients"]

    assert interactions["one_minus_t_R"] == pytest.approx(0.7708193944)
    assert interactions["a_H"] == pytest.approx(0.4301762293)
    assert interactions["x_H_over_Lpp"] == pytest.approx(-0.416)
    assert interactions["k_x"] == pytest.approx(0.555)
    assert interactions["epsilon"] is None
    assert interactions["one_minus_w_R"] is None


def test_epsilon_and_rudder_wake_are_only_calculated_from_supplied_propeller_wake():
    report = _estimate(one_minus_w_p=0.5574714837527233)
    interactions = report["project_enu_effective_interaction_coefficients"]

    assert interactions["epsilon"] == pytest.approx(1.1611646477, abs=1e-9)
    assert interactions["one_minus_w_R"] == pytest.approx(0.6473161790, abs=1e-9)


def test_fishing_branch_uses_fishing_specific_interaction_regressions():
    report = _estimate(vessel_category="fishing")
    interactions = report["project_enu_effective_interaction_coefficients"]

    assert interactions["a_H"] == pytest.approx(
        1.42 * report["input_geometry"]["CbB_over_L"]
    )
    assert interactions["x_H_over_Lpp"] == pytest.approx(-0.487)


def test_nonzero_trim_is_rejected_until_trim_formula_is_verified():
    with pytest.raises(NotImplementedError, match="even-keel input"):
        _estimate(trim_over_mean_draft=0.1)


def test_invalid_geometry_and_wake_inputs_are_rejected():
    with pytest.raises(ValueError, match="block_coefficient must be between"):
        _estimate(block_coefficient=1.0)

    with pytest.raises(ValueError, match="one_minus_w_p must be in"):
        _estimate(one_minus_w_p=0.0)


def test_published_formula_comparison_does_not_blend_the_two_priors():
    formula = _estimate()
    prior = {
        "project_enu_effective_hull_coefficients": {
            "Y_beta": {"weighted_mean": -0.3067, "weighted_spread": 0.03},
            "Y_r_minus_m_x": {"weighted_mean": 0.0504, "weighted_spread": 0.013},
            "N_beta": {"weighted_mean": -0.1307, "weighted_spread": 0.012},
            "N_r": {"weighted_mean": -0.0505, "weighted_spread": 0.005},
        },
        "single_screw_single_rudder_interaction_priors": {
            "one_minus_t_R": {"weighted_mean": 0.8085, "weighted_spread": 0.078},
            "a_H": {"weighted_mean": 0.3946, "weighted_spread": 0.051},
            "x_H_over_L": {"weighted_mean": -0.4327, "weighted_spread": 0.024},
            "k_x": {"weighted_mean": 0.5318, "weighted_spread": 0.036},
        },
    }

    comparison = compare_yoshimura_formula_with_empirical_prior(formula, prior)

    assert comparison["status"] == (
        "formula_vs_knn_consistency_check_not_external_validation"
    )
    assert (
        comparison["coefficient_comparisons"]["Y_beta"][
            "relative_difference_percent"
        ]
        < 0.0
    )
    assert (
        comparison["coefficient_comparisons"]["N_beta"]["absolute_difference"]
        < 0.001
    )


def test_legacy_2011_interaction_reference_is_kept_separate_from_2025_formula():
    report = _estimate()
    legacy = report["legacy_2011_interaction_reference_not_primary"]["values"]

    assert legacy["one_minus_t_R"] == pytest.approx(0.61)
    assert legacy["a_H"] == pytest.approx(2.10 * 0.7464097225837646 * 9.0 / 48.41)
    assert legacy["x_H_over_Lpp"] == pytest.approx(-0.4)
    assert legacy["k_x"] == pytest.approx(0.55)
    assert legacy["gamma_R"] == pytest.approx(0.4258590427)
    assert legacy["l_R_over_Lpp"] == pytest.approx(-0.9)


def test_formula_vs_knn_cross_check_records_shared_database_relationship():
    formula = _estimate()
    prior = {
        "project_enu_effective_hull_coefficients": {
            "Y_beta": {"weighted_mean": -0.3067, "weighted_spread": 0.03},
            "Y_r_minus_m_x": {"weighted_mean": 0.0504, "weighted_spread": 0.013},
            "N_beta": {"weighted_mean": -0.1307, "weighted_spread": 0.012},
            "N_r": {"weighted_mean": -0.0505, "weighted_spread": 0.005},
        },
        "single_screw_single_rudder_interaction_priors": {
            "one_minus_t_R": {"weighted_mean": 0.8085, "weighted_spread": 0.078},
            "a_H": {"weighted_mean": 0.3946, "weighted_spread": 0.051},
            "x_H_over_L": {"weighted_mean": -0.4327, "weighted_spread": 0.024},
            "k_x": {"weighted_mean": 0.5318, "weighted_spread": 0.036},
            "gamma_R_plus": {"weighted_mean": 0.5599, "weighted_spread": 0.0876},
            "gamma_R_minus": {"weighted_mean": 0.3424, "weighted_spread": 0.0563},
            "l_R_over_L": {"weighted_mean": -0.9005, "weighted_spread": 0.0795},
        },
    }

    comparison = compare_yoshimura_formula_with_empirical_prior(formula, prior)

    assert comparison["evidence_relationship"].startswith(
        "The published formulas and the S1-S20 subset are related"
    )
    assert "legacy_2011_gamma_R" in comparison["coefficient_comparisons"]
    assert "legacy_2011_l_R_over_Lpp" in comparison["coefficient_comparisons"]


def test_2025_epsilon_and_rudder_wake_satisfy_definition_identity():
    one_minus_w_p = 0.56
    report = _estimate(one_minus_w_p=one_minus_w_p)
    interactions = report["project_enu_effective_interaction_coefficients"]

    assert interactions["one_minus_w_R"] == pytest.approx(
        interactions["epsilon"] * one_minus_w_p
    )
