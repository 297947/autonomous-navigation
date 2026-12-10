import pytest

from shipnav.ship_model.propeller_open_water import OpenWaterPolynomial
from shipnav.ship_model.propeller_powering import (
    solve_single_screw_propeller_operating_point,
    solve_single_screw_speed_at_fixed_shaft_rate,
)


def _curve():
    return OpenWaterPolynomial(
        kt_coefficients=(0.30, -0.20),
        kq_coefficients=(0.04, -0.02),
        j_min=0.05,
        j_max=1.5,
        curve_id="synthetic_monotonic_ahead_curve",
    )


def test_propeller_operating_point_solves_thrust_rpm_torque_and_power_balance():
    result = solve_single_screw_propeller_operating_point(
        ship_speed_mps=4.0,
        resistance_total_n=20_000.0,
        propeller_diameter_m=1.5,
        water_density_kg_m3=1025.0,
        wake_fraction=0.4,
        thrust_deduction=0.2,
        open_water_curve=_curve(),
        relative_rotative_efficiency=0.99,
        shaft_efficiency=0.99,
    )

    assert result.status == "solved"
    assert result.advance_ratio == pytest.approx(0.34964, abs=1e-4)
    assert result.shaft_rate_rps > 0.0
    assert result.shaft_rate_rpm == pytest.approx(result.shaft_rate_rps * 60.0)
    assert result.gross_propeller_thrust_n == pytest.approx(25_000.0, rel=1e-8)
    assert result.effective_hull_thrust_n == pytest.approx(20_000.0, rel=1e-8)
    assert result.propeller_torque_nm > 0.0
    assert result.open_water_power_w > 0.0
    assert result.delivered_power_w > result.open_water_power_w
    assert result.shaft_power_w > result.delivered_power_w
    assert 0.0 < result.open_water_efficiency < 1.0
    assert abs(result.power_balance_relative_error) < 1e-8


def test_propeller_operating_point_reports_no_solution_when_thrust_is_outside_curve():
    result = solve_single_screw_propeller_operating_point(
        ship_speed_mps=4.0,
        resistance_total_n=2_000_000.0,
        propeller_diameter_m=1.5,
        water_density_kg_m3=1025.0,
        wake_fraction=0.4,
        thrust_deduction=0.2,
        open_water_curve=_curve(),
    )

    assert result.status == "no_open_water_solution"
    assert result.advance_ratio is None
    assert result.shaft_rate_rpm is None
    assert result.shaft_power_w is None
    assert "does not intersect" in result.reason


@pytest.mark.parametrize(
    ("name", "value", "message"),
    (
        ("wake_fraction", 1.0, "wake_fraction"),
        ("thrust_deduction", 1.0, "thrust_deduction"),
        ("relative_rotative_efficiency", 1.5, "must not exceed 1.2"),
        ("shaft_efficiency", 1.1, "must not exceed 1.0"),
    ),
)
def test_propeller_operating_point_rejects_invalid_propulsion_factors(
    name,
    value,
    message,
):
    arguments = {
        "ship_speed_mps": 4.0,
        "resistance_total_n": 20_000.0,
        "propeller_diameter_m": 1.5,
        "water_density_kg_m3": 1025.0,
        "wake_fraction": 0.4,
        "thrust_deduction": 0.2,
        "open_water_curve": _curve(),
        "relative_rotative_efficiency": 0.99,
        "shaft_efficiency": 0.99,
    }
    arguments[name] = value

    with pytest.raises(ValueError, match=message):
        solve_single_screw_propeller_operating_point(**arguments)


def test_propeller_operating_point_rejects_zero_advance_speed():
    with pytest.raises(ValueError, match="wake_fraction"):
        solve_single_screw_propeller_operating_point(
            ship_speed_mps=4.0,
            resistance_total_n=20_000.0,
            propeller_diameter_m=1.5,
            water_density_kg_m3=1025.0,
            wake_fraction=1.0,
            thrust_deduction=0.2,
            open_water_curve=_curve(),
        )


def test_fixed_rpm_solver_predicts_speed_loss_when_resistance_increases():
    baseline = solve_single_screw_propeller_operating_point(
        ship_speed_mps=4.0,
        resistance_total_n=20_000.0,
        propeller_diameter_m=1.5,
        water_density_kg_m3=1025.0,
        wake_fraction=0.4,
        thrust_deduction=0.2,
        open_water_curve=_curve(),
    )
    assert baseline.status == "solved"

    fixed_rpm = solve_single_screw_speed_at_fixed_shaft_rate(
        shaft_rate_rps=baseline.shaft_rate_rps,
        resistance_function=lambda speed: 25_000.0 * (speed / 4.0) ** 2,
        propeller_diameter_m=1.5,
        water_density_kg_m3=1025.0,
        wake_fraction=0.4,
        thrust_deduction=0.2,
        open_water_curve=_curve(),
        speed_min_mps=0.5,
        speed_max_mps=5.0,
    )

    assert fixed_rpm.status == "solved"
    assert fixed_rpm.ship_speed_mps < 4.0
    assert fixed_rpm.shaft_rate_rps == pytest.approx(baseline.shaft_rate_rps)
    assert abs(fixed_rpm.power_balance_relative_error) < 1e-8


def test_fixed_rpm_solver_reports_no_equilibrium_outside_open_water_domain():
    result = solve_single_screw_speed_at_fixed_shaft_rate(
        shaft_rate_rps=5.0,
        resistance_function=lambda speed: 2_000_000.0,
        propeller_diameter_m=1.5,
        water_density_kg_m3=1025.0,
        wake_fraction=0.4,
        thrust_deduction=0.2,
        open_water_curve=_curve(),
        speed_min_mps=0.5,
        speed_max_mps=5.0,
    )

    assert result.status == "no_fixed_rpm_equilibrium"
    assert result.shaft_rate_rpm is not None
    assert result.shaft_power_w is None
