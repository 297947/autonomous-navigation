from pathlib import Path

import pytest

from scripts.build_target_holtrop_resistance_envelope import (
    build_report,
    load_target_geometry,
)
from shipnav.ship_model.holtrop_mennen_1984 import (
    HoltropMennen1984Parameters,
    build_holtrop_mennen_resistance_envelope,
    build_mmg_resistance_curve,
    estimate_holtrop_mennen_1984,
    holtrop_mennen_1984_form_factor,
)

DESIGN_BASIS = "data/reference_vessels/target_cargo_1000t_design_basis/design_envelope.yaml"


def _published_1984_example():
    return HoltropMennen1984Parameters(
        lpp_m=205.0,
        breadth_m=32.0,
        draft_m=10.0,
        displacement_volume_m3=37500.0,
        block_coefficient=0.5717,
        midship_coefficient=0.98,
        waterplane_area_coefficient=0.75,
        lcb_percent_lwl=-0.75,
        stern_shape_factor=10.0,
        bulb_transverse_area_m2=20.0,
        bulb_center_height_m=4.0,
        transom_area_m2=16.0,
        appendage_wetted_area_m2=50.0,
        appendage_form_factor=1.5,
        water_density_kg_m3=1025.0,
        kinematic_viscosity_m2_s=1.18831e-6,
        forward_draft_m=10.0,
    )


def _target_parameters():
    geometry = load_target_geometry(Path(DESIGN_BASIS))
    return HoltropMennen1984Parameters(
        lpp_m=geometry["Lpp_m"],
        breadth_m=geometry["B_m"],
        draft_m=geometry["draft_m"],
        displacement_volume_m3=geometry["displacement_volume_m3"],
        block_coefficient=geometry["Cb"],
        midship_coefficient=0.98,
        waterplane_area_coefficient=0.90,
        lcb_percent_lwl=0.0,
        stern_shape_factor=0.0,
        bulb_transverse_area_m2=0.0,
        bulb_center_height_m=0.0,
        transom_area_m2=0.0,
        appendage_wetted_area_m2=0.0,
        water_density_kg_m3=1025.0,
        kinematic_viscosity_m2_s=1.19e-6,
        forward_draft_m=3.0,
    )


def test_holtrop_1984_form_factor_matches_published_example():
    form_factor, l_run = holtrop_mennen_1984_form_factor(
        _published_1984_example()
    )

    assert l_run == pytest.approx(81.385, abs=0.02)
    assert form_factor == pytest.approx(1.185, abs=0.002)


def test_holtrop_1984_reproduces_published_friction_and_appendage_components():
    result = estimate_holtrop_mennen_1984(
        speed_mps=25.0 * 0.514444,
        parameters=_published_1984_example(),
    )

    assert result.resistance_frictional_n == pytest.approx(869_600.0, rel=0.002)
    assert result.resistance_appendage_n == pytest.approx(8_830.0, rel=0.01)
    assert result.form_factor_1_plus_k1 == pytest.approx(1.185, abs=0.002)
    assert result.resistance_total_n > result.resistance_frictional_n


def test_target_geometry_produces_finite_positive_deep_water_resistance():
    parameters = _target_parameters()

    results = [
        estimate_holtrop_mennen_1984(speed, parameters)
        for speed in (2.0, 3.0, 4.0, 5.0, 6.0)
    ]

    assert all(result.resistance_total_n > 0.0 for result in results)
    assert all(result.effective_power_w > 0.0 for result in results)
    assert all(result.froude_number < 0.4 for result in results)
    assert all(result.resistance_bulb_n == 0.0 for result in results)
    assert all(result.resistance_transom_n == 0.0 for result in results)


def test_bulb_resistance_is_separated_and_zero_when_bulb_area_is_zero():
    baseline = _target_parameters()
    bulb = HoltropMennen1984Parameters(
        **{
            **baseline.__dict__,
            "bulb_transverse_area_m2": 4.0,
            "bulb_center_height_m": 0.6,
        }
    )

    no_bulb_result = estimate_holtrop_mennen_1984(4.0, baseline)
    bulb_result = estimate_holtrop_mennen_1984(4.0, bulb)

    assert no_bulb_result.resistance_bulb_n == 0.0
    assert bulb_result.resistance_bulb_n > 0.0
    assert bulb_result.wetted_surface_m2 > no_bulb_result.wetted_surface_m2


def test_holtrop_resistance_curve_converts_to_positive_mmg_r0_prime():
    curve = build_mmg_resistance_curve(
        (2.0, 3.0, 4.0, 5.0, 6.0),
        _target_parameters(),
    )

    curve.validate()

    assert len(curve.r0_prime) == 5
    assert all(value > 0.0 for value in curve.r0_prime)
    assert curve.evaluate(4.0) > 0.0


def test_holtrop_resistance_envelope_exports_joint_dimensional_and_mmg_curves():
    parameters = _target_parameters()
    bulb = HoltropMennen1984Parameters(
        **{
            **parameters.__dict__,
            "bulb_transverse_area_m2": 4.0,
            "bulb_center_height_m": 0.6,
        }
    )
    report = build_holtrop_mennen_resistance_envelope(
        (2.0, 3.0, 4.0, 5.0, 6.0),
        (parameters, bulb),
    )

    assert report["scenario_count"] == 2
    assert len(report["summary_by_speed"]) == 5
    for scenario in report["scenarios"]:
        assert len(scenario["resistance_curve"]) == 5
        assert len(scenario["mmg_resistance_curve"]) == 5
        assert all(
            point["R0_prime"] > 0.0
            for point in scenario["mmg_resistance_curve"]
        )


def test_target_resistance_cli_builds_108_hull_form_scenarios():
    report = build_report(load_target_geometry(__import__("pathlib").Path(DESIGN_BASIS)))

    assert report["resistance_envelope"]["scenario_count"] == 108
    assert len(report["resistance_envelope"]["summary_by_speed"]) == 9
    assert report["decisions"]["target_resistance_identified"] is False
    assert report["decisions"]["target_mmg_configuration_updated"] is False
    for point in report["resistance_envelope"]["summary_by_speed"]:
        r0 = point["R0_prime"]
        assert 0.0 < r0["minimum"] <= r0["median"] <= r0["maximum"]


def test_holtrop_rejects_invalid_cp_outside_empirical_domain():
    parameters = _target_parameters()
    invalid = HoltropMennen1984Parameters(
        **{
            **parameters.__dict__,
            "midship_coefficient": 0.90,
        }
    )

    with pytest.raises(ValueError, match="Cp="):
        estimate_holtrop_mennen_1984(4.0, invalid)


def test_holtrop_rejects_nonpositive_speed():
    with pytest.raises(ValueError, match="speed_mps"):
        estimate_holtrop_mennen_1984(0.0, _target_parameters())
