import pytest

from scripts.compare_target_water_domain_mmg_sensitivity import compare_reports


def _report(domain):
    freshwater = domain == "freshwater"
    density = 1000.0 if freshwater else 1025.0
    draft = 3.075 if freshwater else 3.0
    volume = 1000.0 if freshwater else 1_000_000.0 / 1025.0
    advance = 3.2 if freshwater else 3.0
    return {
        "status": "conditional_single_screw_single_rudder_sensitivity_not_target_validation",
        "water_domain": domain,
        "architecture": "single_propeller_single_rudder_fixed_pitch_candidate",
        "hull_model_form": {"Y_beta_source": "knn_s1_s20"},
        "sample_count_requested": 1,
        "sample_count_completed": 1,
        "random_seed": 20261210,
        "nominal_speed_mps": 4.5,
        "hydrostatic_loading_condition": {
            "Lpp_m": 48.41,
            "B_m": 9.0,
            "draft_m": draft,
            "displacement_mass_kg": 1_000_000.0,
            "water_density_kg_m3": density,
            "displacement_volume_m3": volume,
            "Cb": 0.7464097226,
            "operating_draft_m": draft,
        },
        "scenario_records": [
            {
                "status": "completed",
                "metadata": {
                    "source_case_id": "S13",
                    "propeller": {"diameter_m": 1.456},
                    "rudder": {"area_m2": 4.0},
                },
            }
        ],
        "manoeuvring_summaries": {
            "turning_35_starboard": {
                "advance_over_Lpp": {
                    "count": 1,
                    "minimum": advance,
                    "q05": advance,
                    "median": advance,
                    "q95": advance,
                    "maximum": advance,
                }
            }
        },
        "target_vessel_physical_validation_claimed": False,
    }


def test_water_domain_comparison_checks_hydrostatics_and_reports_metric_delta():
    report = compare_reports(_report("seawater"), _report("freshwater"))

    assert report["status"] == (
        "unpaired_inland_coastal_conditional_mmg_sensitivity_comparison"
    )
    assert report["hydrostatic_comparison"][
        "observed_freshwater_to_seawater_draft_ratio"
    ] == pytest.approx(1.025)
    metric = report["manoeuvring_metric_comparisons"][
        "turning_35_starboard"
    ]["advance_over_Lpp"]
    assert metric["freshwater_minus_seawater_median"] == pytest.approx(0.2)
    assert metric["relative_median_change_percent"] == pytest.approx(
        100.0 * 0.2 / 3.0
    )
    assert report["empirical_prior_case_overlap"]["shared_unique_cases"] == 1


def test_water_domain_comparison_rejects_different_random_seeds():
    seawater = _report("seawater")
    freshwater = _report("freshwater")
    freshwater["random_seed"] = 99

    with pytest.raises(ValueError, match="random_seed"):
        compare_reports(seawater, freshwater)


def test_water_domain_comparison_rejects_inconsistent_freshwater_draft():
    seawater = _report("seawater")
    freshwater = _report("freshwater")
    freshwater["hydrostatic_loading_condition"]["draft_m"] = 3.0
    freshwater["hydrostatic_loading_condition"]["operating_draft_m"] = 3.0

    with pytest.raises(ValueError, match="density ratio"):
        compare_reports(seawater, freshwater)
