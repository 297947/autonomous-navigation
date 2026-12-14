from pathlib import Path

import numpy as np
import pytest

from scripts.run_target_conditional_mmg_sensitivity import (
    NOMINAL_SPEED_MPS,
    RESISTANCE_SPEED_GRID_MPS,
    build_conditional_model,
    run_sensitivity,
    simulate_turning_circle,
    summarize_manoeuvring_records,
)
from shipnav.schemas.navigation import ShipState
from shipnav.ship_model.holtrop_mennen_1984 import build_mmg_resistance_curve
from shipnav.ship_model.mmg_empirical_prior import load_public_mmg_prior_dataset
from shipnav.ship_model.mmg_prior_ensemble import generate_target_mmg_prior_ensemble
from shipnav.ship_model.mmg_shallow_water import (
    build_mmg_shallow_water_resistance_curve,
)
from shipnav.ship_model.target_holtrop_scenarios import (
    DEFAULT_DESIGN_BASIS,
    build_target_scenarios,
    derive_density_loading_condition,
    load_target_geometry,
)
from shipnav.ship_model.wageningen_b_series import load_wageningen_b_series_coefficients

DESIGN_BASIS = Path(DEFAULT_DESIGN_BASIS)
DATASET_PATH = Path("data/empirical_priors/yoshimura_2025_s1_s20_public_subset.csv")


def _conditional_model(
    y_beta_source="knn_s1_s20",
    water_domain="seawater",
    h_over_t=None,
    operating_mode="constant_speed",
):
    reference_geometry = load_target_geometry(DESIGN_BASIS)
    geometry = (
        derive_density_loading_condition(reference_geometry, 1000.0)
        if water_domain == "freshwater"
        else reference_geometry
    )
    target_geometry = {
        "lpp_m": geometry["Lpp_m"],
        "breadth_m": geometry["B_m"],
        "draft_m": geometry["draft_m"],
        "displacement_mass_kg": geometry["displacement_mass_kg"],
        "water_density_kg_m3": geometry["water_density_kg_m3"],
    }
    dataset = load_public_mmg_prior_dataset(DATASET_PATH)
    ensemble = generate_target_mmg_prior_ensemble(
        dataset,
        target_geometry,
        sample_count=1,
        random_seed=20261210,
    )
    parameters = build_target_scenarios(geometry)[53]
    resistance_curve = (
        build_mmg_shallow_water_resistance_curve(
            RESISTANCE_SPEED_GRID_MPS,
            parameters,
            h_over_t,
        )
        if h_over_t is not None
        else build_mmg_resistance_curve(
            RESISTANCE_SPEED_GRID_MPS,
            parameters,
        )
    )
    model, metadata = build_conditional_model(
        ensemble["samples"][0],
        geometry,
        resistance_curve,
        parameters,
        load_wageningen_b_series_coefficients(),
        y_beta_source=y_beta_source,
        hardware_reference_geometry=reference_geometry,
        h_over_t=h_over_t,
        operating_mode=operating_mode,
    )
    return model, metadata


def test_conditional_single_screw_model_builds_from_joint_prior_sample():
    model, metadata = _conditional_model()

    assert model.lpp_m == pytest.approx(48.41)
    assert model.draft_m == pytest.approx(3.0)
    assert metadata["propeller"]["nominal_shaft_rate_rps"] > 0.0
    assert metadata["propeller"]["nominal_shaft_power_w"] > 0.0
    assert metadata["rudder"]["area_m2"] == pytest.approx(
        5.0 / (56.85 * 3.14) * 48.41 * 3.0
    )
    assert model.propeller.wake_law.kind == "constant"
    assert model.propeller.thrust_deduction == pytest.approx(
        metadata["propeller"]["thrust_deduction_t_P"]
    )
    force_balance = metadata["nominal_straight_ahead_force_balance"]
    assert abs(force_balance["total_force_x_n"]) < 1.0
    assert abs(force_balance["total_force_y_n"]) < 1.0e-8
    assert abs(force_balance["total_yaw_moment_nm"]) < 1.0e-8


def test_conditional_single_screw_model_advances_one_finite_rk4_step():
    model, metadata = _conditional_model()
    state = ShipState(
        x_m=0.0,
        y_m=0.0,
        heading_rad=0.0,
        surge_mps=NOMINAL_SPEED_MPS,
        sway_mps=0.0,
        yaw_rate_radps=0.0,
    )

    result = model.step(
        state,
        rudder_angle_rad=0.0,
        propeller_rps=metadata["propeller"]["nominal_shaft_rate_rps"],
        time_step_s=0.01,
    )

    assert np.all(
        np.isfinite(
            [
                result.x_m,
                result.y_m,
                result.heading_rad,
                result.surge_mps,
                result.sway_mps,
                result.yaw_rate_radps,
            ]
        )
    )


def test_conditional_turning_runner_reports_finite_short_horizon():
    model, metadata = _conditional_model()

    report = simulate_turning_circle(
        model,
        shaft_rps=metadata["propeller"]["nominal_shaft_rate_rps"],
        direction="starboard",
        dt_s=0.05,
        duration_s=5.0,
    )

    assert report["status"] in ("completed", "diverged")
    assert report["direction"] == "starboard"
    if report["status"] == "completed":
        assert np.isfinite(report["max_yaw_rate_deg_s"])
        assert report["final_speed_mps"] > 0.0


def test_port_and_starboard_turning_summaries_use_emitted_tail_metric_names():
    records = [
        {
            "turning_35_starboard": {
                "status": "completed",
                "advance_over_Lpp": 3.1,
                "tactical_diameter_over_Lpp": 2.8,
                "max_yaw_rate_deg_s": 2.7,
                "tail_mean_yaw_rate_deg_s": 1.8,
                "tail_mean_speed_mps": 0.9,
                "tail_kinematic_diameter_over_Lpp": 1.2,
            },
            "turning_35_port": {
                "status": "completed",
                "advance_over_Lpp": 3.0,
                "tactical_diameter_over_Lpp": 2.5,
                "max_yaw_rate_deg_s": 2.9,
                "tail_mean_yaw_rate_deg_s": 1.7,
                "tail_mean_speed_mps": 0.95,
                "tail_kinematic_diameter_over_Lpp": 1.4,
            },
            "zigzag_10_10_starboard_first": {
                "status": "completed",
                "t_A_prime": 1.5,
                "first_overshoot_deg": 5.0,
                "second_overshoot_deg": 10.0,
            },
            "zigzag_20_20_starboard_first": {
                "status": "completed",
                "t_A_prime": 1.8,
                "first_overshoot_deg": 15.0,
                "second_overshoot_deg": 20.0,
            },
        }
    ]

    summaries = summarize_manoeuvring_records(records)

    assert summaries["turning_35_port"]["tail_mean_yaw_rate_deg_s"]["median"] == (
        pytest.approx(1.7)
    )
    assert summaries["turning_35_port"]["tail_mean_speed_mps"]["median"] == (
        pytest.approx(0.95)
    )
    assert summaries["turning_35_port"]["tail_kinematic_diameter_over_Lpp"][
        "median"
    ] == pytest.approx(1.4)
    assert summaries["turning_35_starboard"]["tail_mean_yaw_rate_deg_s"][
        "median"
    ] == pytest.approx(1.8)



def test_y_beta_formula_and_knn_are_kept_as_separate_paired_model_forms():
    knn_model, knn_metadata = _conditional_model("knn_s1_s20")
    formula_model, formula_metadata = _conditional_model("yoshimura_2025_formula")

    assert knn_metadata["hull_model_form"]["Y_beta_source"] == "knn_s1_s20"
    assert formula_metadata["hull_model_form"]["Y_beta_source"] == (
        "yoshimura_2025_formula"
    )
    assert formula_model.hull_derivatives.y_beta == pytest.approx(-0.3750830761)
    assert knn_model.hull_derivatives.y_beta == pytest.approx(
        knn_metadata["hull_model_form"]["Y_beta_knn_sample"]
    )
    assert formula_model.hull_derivatives.y_beta != pytest.approx(
        knn_model.hull_derivatives.y_beta
    )
    assert formula_metadata["hull_model_form"]["scope"].startswith("Y_beta_only")


def test_freshwater_conditional_mmg_adjusts_draft_but_keeps_propeller_and_rudder_hardware_fixed():
    seawater_model, seawater_metadata = _conditional_model(water_domain="seawater")
    freshwater_model, freshwater_metadata = _conditional_model(
        water_domain="freshwater"
    )

    assert seawater_model.draft_m == pytest.approx(3.0)
    assert seawater_model.water_density_kg_m3 == pytest.approx(1025.0)
    assert freshwater_model.draft_m == pytest.approx(3.075)
    assert freshwater_model.water_density_kg_m3 == pytest.approx(1000.0)
    assert freshwater_model.mass_properties.mass_kg == pytest.approx(
        seawater_model.mass_properties.mass_kg
    )
    assert freshwater_metadata["propeller"]["diameter_m"] == pytest.approx(
        seawater_metadata["propeller"]["diameter_m"]
    )
    assert freshwater_metadata["rudder"]["area_m2"] == pytest.approx(
        seawater_metadata["rudder"]["area_m2"]
    )


def test_shallow_water_resistance_is_coupled_into_conditional_mmg_and_power_balance():
    deep_model, deep_metadata = _conditional_model()
    shallow_model, shallow_metadata = _conditional_model(h_over_t=1.5)

    assert shallow_metadata["resistance_model"] == (
        "Holtrop_Mennen_1984_plus_Millward_viscous_increment"
    )
    assert shallow_metadata["h_over_t"] == pytest.approx(1.5)
    assert shallow_metadata["water_depth_m"] == pytest.approx(4.5)
    assert shallow_metadata["additional_shallow_resistance_n"] > 0.0
    assert shallow_metadata["operating_resistance_n"] > (
        shallow_metadata["deep_water_resistance_n"]
    )
    assert shallow_metadata["operating_resistance_n"] == pytest.approx(
        shallow_metadata["deep_water_resistance_n"]
        + shallow_metadata["additional_shallow_resistance_n"]
    )
    assert shallow_metadata["propeller"]["nominal_shaft_power_w"] > (
        deep_metadata["propeller"]["nominal_shaft_power_w"]
    )
    assert shallow_model.resistance_curve.evaluate(NOMINAL_SPEED_MPS) > (
        deep_model.resistance_curve.evaluate(NOMINAL_SPEED_MPS)
    )


def test_shallow_water_mmg_uses_constant_speed_powering_policy_and_records_scope():
    report = run_sensitivity(
        DESIGN_BASIS,
        DATASET_PATH,
        sample_count=1,
        random_seed=20261210,
        dt_s=0.05,
        duration_s=15.0,
        h_over_t=3.0,
    )

    assert report["shallow_water_condition"]["enabled"] is True
    assert report["shallow_water_condition"]["h_over_t"] == pytest.approx(3.0)
    assert report["shallow_water_condition"]["water_depth_m"] == pytest.approx(9.0)
    assert report["shallow_water_condition"]["operating_point_policy"] == (
        "recalculate_propeller_shaft_rate_to_hold_nominal_speed"
    )
    assert report["resistance"]["method"] == (
        "Holtrop_Mennen_1984_plus_Millward_1989_resistance_increment"
    )
    assert "No squat, trim" in " ".join(report["limitations"])
    assert report["target_vessel_physical_validation_claimed"] is False


def test_fixed_deep_water_rpm_branch_predicts_shallow_water_equilibrium_speed_loss():
    deep_model, deep_metadata = _conditional_model()
    shallow_model, shallow_metadata = _conditional_model(
        h_over_t=1.5,
        operating_mode="fixed_deep_water_rpm",
    )

    deep_rate = deep_metadata["propeller"]["nominal_shaft_rate_rpm"]
    shallow_rate = shallow_metadata["propeller"]["nominal_shaft_rate_rpm"]
    shallow_speed = shallow_metadata["propeller"]["operating_speed_mps"]

    assert shallow_metadata["propeller"]["operating_mode"] == "fixed_deep_water_rpm"
    assert shallow_rate == pytest.approx(deep_rate, rel=1e-10)
    assert shallow_speed < NOMINAL_SPEED_MPS
    assert shallow_metadata["propeller"]["fixed_rpm_equilibrium"]["status"] == "solved"
    force_balance = shallow_metadata["nominal_straight_ahead_force_balance"]
    assert abs(force_balance["total_force_x_n"]) < 1.0
    assert shallow_model.resistance_curve.evaluate(shallow_speed) > (
        deep_model.resistance_curve.evaluate(NOMINAL_SPEED_MPS)
    )


def test_fixed_rpm_mode_is_recorded_in_conditional_sensitivity_report():
    report = run_sensitivity(
        DESIGN_BASIS,
        DATASET_PATH,
        sample_count=1,
        random_seed=20261210,
        dt_s=0.05,
        duration_s=15.0,
        h_over_t=1.5,
        operating_mode="fixed_deep_water_rpm",
    )

    assert report["operating_mode"] == "fixed_deep_water_rpm"
    assert report["shallow_water_condition"]["operating_point_policy"] == (
        "hold_deep_water_shaft_rate_and_solve_equilibrium_speed"
    )
    assert report["operating_speed_mps"]["median"] < NOMINAL_SPEED_MPS
    assert report["target_vessel_physical_validation_claimed"] is False
