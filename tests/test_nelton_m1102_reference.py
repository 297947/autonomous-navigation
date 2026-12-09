import math

import pytest

from shipnav.schemas.navigation import ShipState
from shipnav.ship_model.nelton_m1102_reference import (
    M1102RudderActuator,
    NeltonM1102ReferenceModel,
)


def initial_state():
    return ShipState(
        x_m=0.0,
        y_m=0.0,
        heading_rad=0.0,
        surge_mps=1.646,
        sway_mps=0.0,
        yaw_rate_radps=0.0,
    )


def test_m1102_public_parameter_set_and_open_water_curve_are_loaded():
    model = NeltonM1102ReferenceModel()
    p = model.parameters

    assert p.lpp_m == pytest.approx(6.217)
    assert p.displacement_volume_m3 == pytest.approx(1.362)
    assert p.propeller_position_over_lpp == pytest.approx(-0.491)
    assert p.propeller_diameter_m == pytest.approx(0.2331)
    assert len(p.kt_coefficients) == 5
    assert len(p.kq_coefficients) == 5
    assert p.kt_coefficients == pytest.approx(
        (0.40274, -0.32945, -0.18264, 0.21775, -0.10393)
    )


def test_m1102_force_breakdown_is_finite_at_straight_ahead_condition():
    model = NeltonM1102ReferenceModel()
    forces = model.force_breakdown_native(
        surge_mps=1.646,
        sway_midship_starboard_mps=0.0,
        yaw_rate_clockwise_radps=0.0,
        rudder_starboard_rad=0.0,
        propeller_rps=9.3,
    )

    assert all(
        math.isfinite(value)
        for value in (
            forces.x_h_n,
            forces.y_h_n,
            forces.n_h_nm,
            forces.x_p_n,
            forces.x_r_n,
            forces.y_r_n,
            forces.n_r_nm,
            forces.kt,
            forces.advance_ratio,
            forces.wake_fraction,
        )
    )
    assert forces.y_h_n == pytest.approx(0.0, abs=1e-12)
    assert forces.n_h_nm == pytest.approx(0.0, abs=1e-12)
    assert forces.x_r_n == pytest.approx(0.0, abs=1e-12)
    assert forces.y_r_n == pytest.approx(0.0, abs=1e-12)
    assert forces.n_r_nm == pytest.approx(0.0, abs=1e-12)
    assert forces.kt > 0.0


def test_m1102_resistance_sign_branches_are_explicit_and_distinct():
    physical = NeltonM1102ReferenceModel("physical_drag")
    literal = NeltonM1102ReferenceModel("literal_equation")

    physical_forces = physical.force_breakdown_native(1.646, 0.0, 0.0, 0.0, 9.3)
    literal_forces = literal.force_breakdown_native(1.646, 0.0, 0.0, 0.0, 9.3)

    assert physical_forces.x_h_n < 0.0
    assert literal_forces.x_h_n > 0.0


def test_m1102_physical_drag_branch_has_negative_initial_surge_acceleration():
    model = NeltonM1102ReferenceModel("physical_drag")
    state = model.step(initial_state(), 0.0, 9.3, 0.01)

    # The Table 1 resistance is slightly greater than the thrust implied by
    # Table 35 wP0/tP at this exact initial condition.
    assert state.surge_mps < 1.646


def test_m1102_port_rudder_produces_port_positive_yaw_acceleration():
    model = NeltonM1102ReferenceModel("physical_drag")
    state = initial_state()

    for _ in range(20):
        state = model.step(state, math.radians(5.0), 9.3, 0.01)

    assert state.yaw_rate_radps > 0.0


def test_m1102_step_is_invariant_to_arbitrary_density_in_nondimensional_model():
    state = initial_state()
    model_rho_1 = NeltonM1102ReferenceModel(density_kg_m3=1.0)
    model_rho_1025 = NeltonM1102ReferenceModel(density_kg_m3=1025.0)

    result_1 = model_rho_1.step(state, math.radians(3.0), 9.3, 0.01)
    result_1025 = model_rho_1025.step(state, math.radians(3.0), 9.3, 0.01)

    assert result_1.x_m == pytest.approx(result_1025.x_m, rel=1e-10, abs=1e-12)
    assert result_1.y_m == pytest.approx(result_1025.y_m, rel=1e-10, abs=1e-12)
    assert result_1.surge_mps == pytest.approx(
        result_1025.surge_mps, rel=1e-10, abs=1e-12
    )
    assert result_1.sway_mps == pytest.approx(
        result_1025.sway_mps, rel=1e-10, abs=1e-12
    )
    assert result_1.yaw_rate_radps == pytest.approx(
        result_1025.yaw_rate_radps, rel=1e-10, abs=1e-12
    )


def test_m1102_rudder_actuator_obeys_model_scale_rate_and_angle_limits():
    actuator = M1102RudderActuator()

    for _ in range(100):
        actual = actuator.step(math.radians(35.0), 0.01)

    assert math.degrees(actual) == pytest.approx(2.32, abs=1e-9)

    for _ in range(2000):
        actual = actuator.step(math.radians(90.0), 0.01)

    assert math.degrees(actual) == pytest.approx(35.0, abs=1e-9)


def test_m1102_rejects_environmental_forcing_not_present_in_source_model():
    model = NeltonM1102ReferenceModel()

    with pytest.raises(NotImplementedError, match="calm-water only"):
        model.step(initial_state(), 0.0, 9.3, 0.01, environment=object())


def test_m1102_rk4_step_remains_finite_over_short_manoeuvring_interval():
    model = NeltonM1102ReferenceModel("physical_drag")
    state = initial_state()

    for _ in range(1000):
        state = model.step(state, math.radians(-10.0), 9.3, 0.01)

    assert all(
        math.isfinite(value)
        for value in (
            state.x_m,
            state.y_m,
            state.heading_rad,
            state.surge_mps,
            state.sway_mps,
            state.yaw_rate_radps,
        )
    )



def test_m1102_drift_angle_sign_ambiguity_is_explicit():
    printed = NeltonM1102ReferenceModel(
        resistance_sign_mode="physical_drag",
        drift_angle_sign_mode="printed_eq32",
    )
    figure = NeltonM1102ReferenceModel(
        resistance_sign_mode="physical_drag",
        drift_angle_sign_mode="figure13_consistent",
    )

    printed_forces = printed.force_breakdown_native(1.646, -0.1, 0.0, 0.0, 9.3)
    figure_forces = figure.force_breakdown_native(1.646, -0.1, 0.0, 0.0, 9.3)

    assert printed_forces.beta_rad < 0.0
    assert figure_forces.beta_rad > 0.0
    assert printed.drift_angle_sign_mode == "printed_eq32"
    assert figure.drift_angle_sign_mode == "figure13_consistent"


def test_m1102_figure_coordinate_drift_branch_remains_finite_for_initial_turn():
    model = NeltonM1102ReferenceModel(
        resistance_sign_mode="physical_drag",
        drift_angle_sign_mode="figure13_consistent",
    )
    state = initial_state()

    for _ in range(1000):
        state = model.step(state, math.radians(-35.0), 9.3, 0.01)

    assert all(
        math.isfinite(value)
        for value in (
            state.x_m,
            state.y_m,
            state.heading_rad,
            state.surge_mps,
            state.sway_mps,
            state.yaw_rate_radps,
        )
    )



def test_m1102_table36_acceptance_gate_requires_all_manoeuvres_and_tolerance():
    from scripts.run_nelton_m1102_reference_validation import (
        BEST_CANDIDATE_BRANCH,
        TABLE36,
        validate_close_reproduction,
    )

    comparison = {
        manoeuvre: {
            metric: {"relative_error_percent": 0.5}
            for metric in metrics
        }
        for manoeuvre, metrics in TABLE36.items()
    }
    branch = {
        "table36_comparison": comparison,
        **{
            manoeuvre: {"status": "completed"}
            for manoeuvre in (
                "turning_35_starboard",
                "turning_35_port",
                "zigzag_10_10_starboard",
                "zigzag_10_10_port",
                "zigzag_20_20_starboard",
                "zigzag_20_20_port",
            )
        },
    }
    report = {"branches": {BEST_CANDIDATE_BRANCH: branch}}

    assert validate_close_reproduction(report) == []

    comparison["turning_35_starboard"]["advance_over_Lpp"][
        "relative_error_percent"
    ] = 3.6
    errors = validate_close_reproduction(report)
    assert any("exceeds 3.5%" in error for error in errors)
