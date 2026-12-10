import math
from pathlib import Path

import pytest

from shipnav.schemas.navigation import ShipState
from shipnav.ship_model.mmg_inverse_dynamics import MMGMassProperties
from shipnav.ship_model.mmg_rudder import (
    RudderGeometry,
    RudderInteractionParameters,
)
from shipnav.ship_model.mmg_single_screw import (
    MMGBetaHullDerivatives,
    MMGSingleScrewSingleRudderModel,
    PropellerWakeLaw,
    ResistanceCoefficientCurve,
    SingleRudderConfiguration,
    SingleScrewPropellerConfiguration,
)
from shipnav.ship_model.nelton_m1102_reference import NeltonM1102ReferenceModel
from shipnav.ship_model.propeller_open_water import OpenWaterPolynomial
from shipnav.ship_model.propulsion_layout import PropellerStation


def _generic_model_from_m1102():
    density = 1025.0
    reference = NeltonM1102ReferenceModel(
        resistance_sign_mode="physical_drag",
        drift_angle_sign_mode="figure13_consistent",
        density_kg_m3=density,
    )
    p = reference.parameters
    mass = density * p.displacement_volume_m3
    added_mass_scale = 0.5 * density * p.lpp_m**2 * p.draft_m
    added_inertia_scale = added_mass_scale * p.lpp_m**2
    mass_properties = MMGMassProperties(
        mass_kg=mass,
        added_mass_x_kg=p.m_x_prime * added_mass_scale,
        added_mass_y_kg=p.m_y_prime * added_mass_scale,
        inertia_zg_kgm2=mass * (p.k_zz_over_lpp * p.lpp_m) ** 2,
        added_inertia_z_kgm2=p.j_z_prime * added_inertia_scale,
        x_g_m=p.x_g_m,
    )
    hull = MMGBetaHullDerivatives(
        x_beta_beta=p.x_vv,
        x_beta_r=-p.x_vr,
        x_rr=p.x_rr,
        x_beta4=p.x_vvvv,
        y_beta=-p.y_v,
        y_r=p.y_r,
        y_beta3=-p.y_vvv,
        y_beta2_r=p.y_vvr,
        y_beta_r2=-p.y_vrr,
        y_r3=p.y_rrr,
        n_beta=-p.n_v,
        n_r=p.n_r,
        n_beta3=-p.n_vvv,
        n_beta2_r=p.n_vvr,
        n_beta_r2=-p.n_vrr,
        n_r3=p.n_rrr,
    )
    propeller = SingleScrewPropellerConfiguration(
        station=PropellerStation(
            station_id="CP401",
            x_over_lpp=p.propeller_position_over_lpp,
            y_over_lpp=0.0,
            diameter_m=p.propeller_diameter_m,
        ),
        open_water_curve=OpenWaterPolynomial(
            kt_coefficients=p.kt_coefficients,
            kq_coefficients=p.kq_coefficients,
            j_min=0.0,
            j_max=1.5,
            curve_id="M1102_CP401",
        ),
        wake_law=PropellerWakeLaw(
            kind="gaussian",
            w_p0=p.w_p0,
            gaussian_coefficient=4.0,
        ),
        thrust_deduction=p.t_p,
    )
    rudder = SingleRudderConfiguration(
        geometry=RudderGeometry(
            rudder_id="M1102_R1",
            area_m2=p.rudder_area_m2,
            height_m=p.rudder_height_m,
            x_r_over_lpp=p.rudder_position_over_lpp,
        ),
        interaction=RudderInteractionParameters(
            one_minus_t_r=1.0 - p.t_r,
            a_h=p.a_h,
            x_h_over_lpp=p.x_h_over_lpp,
            epsilon=p.epsilon,
            kappa=p.kappa,
            gamma_r_plus=p.gamma_r_plus,
            gamma_r_minus=p.gamma_r_minus,
            l_r_over_lpp=p.l_r_over_lpp,
            eta=p.eta,
        ),
    )
    model = MMGSingleScrewSingleRudderModel(
        lpp_m=p.lpp_m,
        draft_m=p.draft_m,
        water_density_kg_m3=density,
        mass_properties=mass_properties,
        hull_derivatives=hull,
        resistance_curve=ResistanceCoefficientCurve(
            speed_mps=(0.1, 5.0),
            r0_prime=(abs(p.r0_prime_table35), abs(p.r0_prime_table35)),
        ),
        propeller=propeller,
        rudder=rudder,
        lateral_basis="sin_beta",
    )
    return model, reference


@pytest.mark.parametrize(
    ("sway_port", "yaw_ccw", "rudder_port"),
    (
        (0.0, 0.0, 0.0),
        (0.10, 0.015, math.radians(5.0)),
        (-0.12, -0.01, math.radians(-8.0)),
    ),
)
def test_generic_single_screw_backend_matches_m1102_component_forces(
    sway_port,
    yaw_ccw,
    rudder_port,
):
    generic, reference = _generic_model_from_m1102()
    p = reference.parameters
    state = ShipState(
        x_m=0.0,
        y_m=0.0,
        heading_rad=0.7,
        surge_mps=1.646,
        sway_mps=sway_port,
        yaw_rate_radps=yaw_ccw,
    )
    sway_midship_port = state.sway_mps - p.x_g_m * state.yaw_rate_radps
    native = reference.force_breakdown_native(
        surge_mps=state.surge_mps,
        sway_midship_starboard_mps=-sway_midship_port,
        yaw_rate_clockwise_radps=-state.yaw_rate_radps,
        rudder_starboard_rad=-rudder_port,
        propeller_rps=9.3,
    )
    actual = generic.force_breakdown(state, rudder_port, 9.3)

    assert actual.hull_wrench.force_x_n == pytest.approx(native.x_h_n, rel=1e-10)
    assert actual.hull_wrench.force_y_n == pytest.approx(-native.y_h_n, rel=1e-10)
    assert actual.hull_wrench.yaw_moment_nm == pytest.approx(-native.n_h_nm, rel=1e-10)
    assert actual.propeller_load.effective_thrust_n == pytest.approx(
        native.x_p_n, rel=1e-10
    )
    assert actual.rudder_load.body_wrench.force_x_n == pytest.approx(
        native.x_r_n, rel=1e-10
    )
    assert actual.rudder_load.body_wrench.force_y_n == pytest.approx(
        -native.y_r_n, rel=1e-10
    )
    assert actual.rudder_load.body_wrench.yaw_moment_nm == pytest.approx(
        -native.n_r_nm, rel=1e-10
    )


def test_generic_single_screw_backend_matches_m1102_rk4_step():
    generic, reference = _generic_model_from_m1102()
    state_generic = ShipState(
        x_m=0.0,
        y_m=0.0,
        heading_rad=0.4,
        surge_mps=1.646,
        sway_mps=0.08,
        yaw_rate_radps=0.012,
    )
    state_reference = state_generic
    rudder = math.radians(7.0)

    for _ in range(100):
        state_generic = generic.step(state_generic, rudder, 9.3, 0.01)
        state_reference = reference.step(state_reference, rudder, 9.3, 0.01)

    assert state_generic.x_m == pytest.approx(state_reference.x_m, abs=1e-9)
    assert state_generic.y_m == pytest.approx(state_reference.y_m, abs=1e-9)
    assert state_generic.heading_rad == pytest.approx(
        state_reference.heading_rad, abs=1e-9
    )
    assert state_generic.surge_mps == pytest.approx(
        state_reference.surge_mps, abs=1e-9
    )
    assert state_generic.sway_mps == pytest.approx(
        state_reference.sway_mps, abs=1e-9
    )
    assert state_generic.yaw_rate_radps == pytest.approx(
        state_reference.yaw_rate_radps, abs=1e-9
    )


def test_generic_single_screw_backend_supports_beta_basis_and_c1c2_wake():
    model, _ = _generic_model_from_m1102()
    model.lateral_basis = "beta"
    wake = PropellerWakeLaw(
        kind="mmg_c1c2",
        w_p0=0.25,
        c1_positive=2.0,
        c2_positive=0.9,
        c1_negative=2.2,
        c2_negative=0.95,
    )

    assert 0.0 <= wake.evaluate(0.1) < 1.0
    assert 0.0 <= wake.evaluate(-0.1) < 1.0
    state = ShipState(
        x_m=0.0,
        y_m=0.0,
        heading_rad=0.0,
        surge_mps=1.646,
        sway_mps=0.0,
        yaw_rate_radps=0.0,
    )
    assert model.force_breakdown(state, 0.0, 9.3).beta_rad == pytest.approx(0.0)


def test_resistance_curve_rejects_extrapolation_and_invalid_wake_law():
    model, _ = _generic_model_from_m1102()
    with pytest.raises(ValueError, match="outside resistance curve domain"):
        model.resistance_curve.evaluate(10.0)

    with pytest.raises(ValueError, match="w_p0 must be in"):
        PropellerWakeLaw(kind="gaussian", w_p0=1.0).validate()


def test_target_prior_draw_can_construct_beta_basis_mmg_backend():
    from scripts.build_target_mmg_prior_package import load_geometry
    from shipnav.ship_model.mmg_empirical_prior import load_public_mmg_prior_dataset
    from shipnav.ship_model.mmg_prior_ensemble import generate_target_mmg_prior_ensemble

    geometry = load_geometry(
        Path(
            "data/reference_vessels/target_cargo_1000t_design_basis/design_envelope.yaml"
        )
    )
    prior = generate_target_mmg_prior_ensemble(
        load_public_mmg_prior_dataset(),
        geometry,
        sample_count=1,
        random_seed=7,
    )
    template, _ = _generic_model_from_m1102()
    model = MMGSingleScrewSingleRudderModel.from_prior_sample(
        prior["samples"][0],
        resistance_curve=template.resistance_curve,
        propeller=template.propeller,
        rudder=template.rudder,
        lateral_basis="beta",
    )

    assert model.lpp_m == pytest.approx(48.41)
    assert model.mass_properties.mass_kg == pytest.approx(1_000_000.0)
    state = ShipState(
        x_m=0.0,
        y_m=0.0,
        heading_rad=0.0,
        surge_mps=1.646,
        sway_mps=0.0,
        yaw_rate_radps=0.0,
    )
    forces = model.force_breakdown(state, 0.0, 9.3)
    assert math.isfinite(forces.total_wrench.force_x_n)
    assert math.isfinite(forces.total_wrench.force_y_n)
    assert math.isfinite(forces.total_wrench.yaw_moment_nm)


def test_yoshimura_empirical_wake_prior_builds_constant_wake_law():
    sample = {
        "propeller_wake_prior": {
            "w_P0": 0.4425285162,
            "status": "implied_empirical_wake_prior_not_measured",
        }
    }

    wake_law = PropellerWakeLaw.from_prior_sample(sample)

    assert wake_law.kind == "constant"
    assert wake_law.w_p0 == pytest.approx(0.4425285162)
    assert wake_law.evaluate(-0.4) == pytest.approx(0.4425285162)
    assert wake_law.evaluate(0.0) == pytest.approx(0.4425285162)
    assert wake_law.evaluate(0.4) == pytest.approx(0.4425285162)


def test_yoshimura_constant_wake_law_requires_prior_wake_fraction():
    with pytest.raises(ValueError, match="missing propeller_wake_prior.w_P0"):
        PropellerWakeLaw.from_prior_sample({"single_screw_single_rudder_interaction": {}})
