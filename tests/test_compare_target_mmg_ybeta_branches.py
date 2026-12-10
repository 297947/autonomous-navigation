import pytest

from scripts.compare_target_mmg_ybeta_branches import (
    compare_paired_y_beta_reports,
)


def _report(source, y_beta_values, metric_scale=1.0):
    records = []
    for sample_id, y_beta in enumerate(y_beta_values):
        record = {
            "status": "completed",
            "metadata": {
                "sample_id": sample_id,
                "source_case_id": f"S{sample_id + 1}",
                "hull_model_form": {
                    "Y_beta_source": source,
                    "Y_beta_used_project_enu": y_beta,
                },
                "propeller": {
                    "diameter_m": 1.45,
                    "wake_fraction": 0.4,
                    "thrust_deduction_t_P": 0.22,
                    "nominal_shaft_rate_rps": 4.5,
                    "nominal_shaft_power_w": 190000.0,
                },
                "rudder": {
                    "area_m2": 4.0,
                    "height_m": 2.45,
                },
            },
            "turning_35_starboard": {
                "status": "completed",
                "advance_over_Lpp": 3.0 * metric_scale,
                "tactical_diameter_over_Lpp": 2.5 * metric_scale,
                "max_yaw_rate_deg_s": 2.7 * metric_scale,
                "tail_mean_yaw_rate_deg_s": 1.8 * metric_scale,
                "tail_mean_speed_mps": 0.9 * metric_scale,
                "tail_kinematic_diameter_over_Lpp": 1.2 * metric_scale,
            },
            "turning_35_port": {
                "status": "completed",
                "advance_over_Lpp": 3.1 * metric_scale,
                "tactical_diameter_over_Lpp": 2.6 * metric_scale,
                "max_yaw_rate_deg_s": 2.8 * metric_scale,
                "tail_mean_yaw_rate_deg_s": 1.7 * metric_scale,
                "tail_mean_speed_mps": 0.8 * metric_scale,
                "tail_kinematic_diameter_over_Lpp": 1.1 * metric_scale,
            },
            "zigzag_10_10_starboard_first": {
                "status": "completed",
                "t_A_prime": 1.5 * metric_scale,
                "first_overshoot_deg": 5.0 * metric_scale,
                "second_overshoot_deg": 10.0 * metric_scale,
            },
            "zigzag_20_20_starboard_first": {
                "status": "completed",
                "t_A_prime": 1.8 * metric_scale,
                "first_overshoot_deg": 15.0 * metric_scale,
                "second_overshoot_deg": 20.0 * metric_scale,
            },
        }
        records.append(record)
    return {
        "status": "conditional_single_screw_single_rudder_sensitivity_not_target_validation",
        "hull_model_form": {"Y_beta_source": source},
        "random_seed": 20261210,
        "sample_count_requested": len(records),
        "scenario_records": records,
    }


def test_paired_y_beta_comparison_uses_identical_samples_and_reports_deltas():
    knn = _report("knn_s1_s20", [-0.30, -0.32])
    formula = _report("yoshimura_2025_formula", [-0.375, -0.375], metric_scale=1.1)

    report = compare_paired_y_beta_reports(knn, formula)

    assert report["status"] == "paired_y_beta_model_form_sensitivity"
    assert report["sample_count_paired_and_completed"] == 2
    assert report["non_Y_beta_input_invariance"]["all_unchanged"] is True
    metric = report["manoeuvring_metric_comparisons"]["turning_35_starboard"][
        "advance_over_Lpp"
    ]
    assert metric["knn_summary"]["median"] == pytest.approx(3.0)
    assert metric["formula_summary"]["median"] == pytest.approx(3.3)
    assert metric["paired_delta_summary"]["median"] == pytest.approx(0.3)


def test_paired_y_beta_comparison_flags_changed_non_y_beta_inputs():
    knn = _report("knn_s1_s20", [-0.30])
    formula = _report("yoshimura_2025_formula", [-0.375])
    formula["scenario_records"][0]["metadata"]["propeller"]["nominal_shaft_power_w"] = (
        195000.0
    )

    report = compare_paired_y_beta_reports(knn, formula)

    assert report["status"] == (
        "paired_y_beta_comparison_with_pairing_or_invariance_warnings"
    )
    assert report["non_Y_beta_input_invariance"]["all_unchanged"] is False
    assert any(
        "nominal_shaft_power_w changed" in error
        for error in report["non_Y_beta_input_invariance"]["errors"]
    )


def test_paired_y_beta_comparison_rejects_wrong_branch_labels_and_seeds():
    knn = _report("knn_s1_s20", [-0.30])
    formula = _report("knn_s1_s20", [-0.375])

    with pytest.raises(ValueError, match="Y_beta_source=yoshimura_2025_formula"):
        compare_paired_y_beta_reports(knn, formula)

    formula = _report("yoshimura_2025_formula", [-0.375])
    formula["random_seed"] = 7
    with pytest.raises(ValueError, match="same random seed"):
        compare_paired_y_beta_reports(knn, formula)
