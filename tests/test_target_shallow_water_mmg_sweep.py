import pytest

from scripts.run_target_shallow_water_mmg_sweep import (
    compare_deep_and_shallow_reports,
)


def _report(h_over_t=None):
    shallow = h_over_t is not None
    return {
        "status": "conditional_single_screw_single_rudder_sensitivity_not_target_validation",
        "architecture": "single_propeller_single_rudder_fixed_pitch_candidate",
        "operating_mode": "constant_speed",
        "random_seed": 20261210,
        "sample_count_requested": 2,
        "water_domain": "freshwater",
        "hull_model_form": {"Y_beta_source": "knn_s1_s20"},
        "target_geometry": {"Lpp_m": 48.41, "draft_m": 3.075},
        "nominal_speed_mps": 4.5,
        "shallow_water_condition": {
            "enabled": shallow,
            "h_over_t": h_over_t,
            "water_depth_m": h_over_t * 3.075 if shallow else None,
            "millward_Dk": 0.644 * h_over_t**-1.72 if shallow else 0.0,
            "operating_point_policy": (
                "recalculate_propeller_shaft_rate_to_hold_nominal_speed"
                if shallow
                else "deep_water_nominal_operating_point"
            ),
        },
        "scenario_records": [
            {
                "status": "completed",
                "metadata": {
                    "sample_id": 0,
                    "source_case_id": "S13",
                    "propeller": {
                        "operating_speed_mps": 4.5,
                        "nominal_shaft_rate_rpm": 280.0 if not shallow else 300.0,
                        "nominal_shaft_power_w": 200000.0 if not shallow else 250000.0,
                    },
                },
                "turning_35_starboard": {"status": "completed"},
                "turning_35_port": {"status": "completed"},
                "zigzag_10_10_starboard_first": {"status": "completed"},
                "zigzag_20_20_starboard_first": {"status": "completed"},
            },
            {
                "status": "completed",
                "metadata": {
                    "sample_id": 1,
                    "source_case_id": "S14",
                    "propeller": {
                        "operating_speed_mps": 4.5,
                        "nominal_shaft_rate_rpm": 285.0 if not shallow else 305.0,
                        "nominal_shaft_power_w": 210000.0 if not shallow else 260000.0,
                    },
                },
                "turning_35_starboard": {"status": "completed"},
                "turning_35_port": {"status": "completed"},
                "zigzag_10_10_starboard_first": {"status": "completed"},
                "zigzag_20_20_starboard_first": {"status": "completed"},
            },
        ],
        "manoeuvring_summaries": {
            "turning_35_starboard": {
                "advance_over_Lpp": {
                    "median": 3.0 if not shallow else 3.2,
                    "minimum": 2.9,
                    "q05": 2.95,
                    "q95": 3.05,
                    "maximum": 3.1,
                },
                "max_yaw_rate_deg_s": {
                    "median": 2.5 if not shallow else 2.3,
                    "minimum": 2.4,
                    "q05": 2.45,
                    "q95": 2.55,
                    "maximum": 2.6,
                },
            }
        },
    }


def test_paired_shallow_water_sweep_compares_same_prior_draws():
    report = compare_deep_and_shallow_reports(
        _report(),
        [_report(3.0), _report(1.5)],
    )

    assert report["status"] == (
        "paired_shallow_water_resistance_coupled_mmg_sensitivity_not_validation"
    )
    assert len(report["paired_sample_identity"]) == 2
    first = report["shallow_water_scenarios"][0]
    assert first["h_over_t"] == pytest.approx(3.0)
    assert first["paired_completed_sample_count"] == 2
    assert first["millward_Dk"] == pytest.approx(0.644 * 3.0**-1.72)
    assert first["manoeuvre_completion"]["shallow_water"][
        "turning_35_starboard"
    ]["completion_rate"] == pytest.approx(1.0)
    assert first["manoeuvring_metric_comparisons"]["turning_35_starboard"][
        "advance_over_Lpp"
    ]["relative_change_percent"] == pytest.approx(100.0 * 0.2 / 3.0)
    assert first["hardware_operating_point"]["shallow_water"][
        "nominal_shaft_power_w"
    ]["median"] == pytest.approx(255000.0)
    assert report["target_vessel_physical_validation_claimed"] is False


def test_paired_shallow_water_sweep_rejects_different_prior_draws():
    deep = _report()
    shallow = _report(2.0)
    shallow["scenario_records"][0]["metadata"]["source_case_id"] = "S20"

    with pytest.raises(ValueError, match="identical paired prior draws"):
        compare_deep_and_shallow_reports(deep, [shallow])


def test_paired_shallow_water_sweep_rejects_wrong_water_domain():
    deep = _report()
    shallow = _report(2.0)
    shallow["water_domain"] = "seawater"

    with pytest.raises(ValueError, match="water domain differs"):
        compare_deep_and_shallow_reports(deep, [shallow])


def test_paired_shallow_water_sweep_requires_resistance_correction_enabled():
    with pytest.raises(ValueError, match="does not enable"):
        compare_deep_and_shallow_reports(_report(), [_report()])


def test_paired_sweep_rejects_mismatched_operating_modes():
    deep = _report()
    shallow = _report(2.0)
    shallow["operating_mode"] = "fixed_deep_water_rpm"

    with pytest.raises(ValueError, match="operating mode differs"):
        compare_deep_and_shallow_reports(deep, [shallow])


def test_paired_shallow_water_sweep_retains_infeasible_draws_in_pair_identity():
    deep = _report()
    shallow = _report(1.5)
    for report in (deep, shallow):
        failed = report["scenario_records"][1]
        failed["status"] = "infeasible_operating_point"
        failed["sample_id"] = failed["metadata"]["sample_id"]
        failed["source_case_id"] = failed["metadata"]["source_case_id"]
        failed["reason"] = "no positive-thrust equilibrium"
        del failed["metadata"]

    paired = compare_deep_and_shallow_reports(deep, [shallow])
    scenario = paired["shallow_water_scenarios"][0]
    assert scenario["paired_prior_draw_count"] == 2
    assert scenario["paired_completed_sample_count"] == 1
    assert len(paired["paired_sample_identity"]) == 2


def test_paired_shallow_water_sweep_rejects_missing_prior_draw_record():
    deep = _report()
    shallow = _report(1.5)
    shallow["scenario_records"].pop()

    with pytest.raises(ValueError, match="do not cover every requested prior draw"):
        compare_deep_and_shallow_reports(deep, [shallow])
