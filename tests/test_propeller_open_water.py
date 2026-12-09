import math

import pytest

from shipnav.ship_model.propeller_open_water import (
    OpenWaterPolynomial,
    PropellerOperatingPoint,
    evaluate_propeller_load,
    evaluate_propulsion_loads,
)
from shipnav.ship_model.propulsion_layout import PropellerStation


CP401_CURVE = OpenWaterPolynomial(
    curve_id="Nelton_M1102_CP401",
    kt_coefficients=(0.40274, -0.32945, -0.18264, 0.21775, -0.10393),
    kq_coefficients=(0.05797, -0.04782, -0.00262, 0.00280, -0.00424),
    j_min=0.0,
    j_max=1.0,
)


def _constant_curve(curve_id="constant"):
    return OpenWaterPolynomial(
        curve_id=curve_id,
        kt_coefficients=(0.2,),
        kq_coefficients=(0.03,),
        j_min=0.0,
        j_max=2.0,
    )


def test_cp401_open_water_polynomial_and_single_propeller_load():
    station = PropellerStation(
        station_id="P1",
        x_over_lpp=-0.491,
        y_over_lpp=0.0,
        diameter_m=0.2331,
    )
    operating = PropellerOperatingPoint(
        station=station,
        shaft_rps=9.3,
        ship_surge_mps=1.646,
        wake_fraction=0.279,
        thrust_deduction=0.211,
    )

    load = evaluate_propeller_load(
        operating,
        CP401_CURVE,
        water_density_kg_m3=1000.0,
        lpp_m=6.217,
    )

    j = 1.646 * (1.0 - 0.279) / (9.3 * 0.2331)
    kt = sum(
        coefficient * j**power
        for power, coefficient in enumerate(CP401_CURVE.kt_coefficients)
    )
    kq = sum(
        coefficient * j**power
        for power, coefficient in enumerate(CP401_CURVE.kq_coefficients)
    )
    thrust = 1000.0 * 9.3**2 * 0.2331**4 * kt
    torque = 1000.0 * 9.3**2 * 0.2331**5 * kq

    assert load.advance_ratio == pytest.approx(j)
    assert load.thrust_coefficient == pytest.approx(kt)
    assert load.torque_coefficient == pytest.approx(kq)
    assert load.thrust_n == pytest.approx(thrust)
    assert load.effective_thrust_n == pytest.approx((1.0 - 0.211) * thrust)
    assert load.torque_nm == pytest.approx(torque)
    assert load.shaft_power_w == pytest.approx(2.0 * math.pi * 9.3 * torque)


def test_twin_screw_equal_thrust_has_zero_differential_yaw_moment():
    curve = _constant_curve()
    stations = (
        PropellerStation("P_port", -0.45, 0.18, 1.5),
        PropellerStation("P_starboard", -0.45, -0.18, 1.5),
    )
    operating_points = [
        PropellerOperatingPoint(station, 8.0, 3.0, 0.2, 0.1)
        for station in stations
    ]

    result = evaluate_propulsion_loads(
        operating_points,
        curves={"P_port": curve, "P_starboard": curve},
        water_density_kg_m3=1025.0,
        lpp_m=48.41,
    )

    assert result.body_wrench.force_x_n > 0.0
    assert result.body_wrench.force_y_n == 0.0
    assert result.body_wrench.yaw_moment_nm == pytest.approx(0.0, abs=1e-9)


def test_twin_screw_differential_thrust_creates_yaw_moment():
    curve = _constant_curve()
    stations = (
        PropellerStation("P_port", -0.45, 0.18, 1.5),
        PropellerStation("P_starboard", -0.45, -0.18, 1.5),
    )
    operating_points = [
        PropellerOperatingPoint(stations[0], 10.0, 3.0, 0.2, 0.0),
        PropellerOperatingPoint(stations[1], 8.0, 3.0, 0.2, 0.0),
    ]

    result = evaluate_propulsion_loads(
        operating_points,
        curves={"P_port": curve, "P_starboard": curve},
        water_density_kg_m3=1025.0,
        lpp_m=48.41,
    )
    port_thrust, starboard_thrust = [
        item.effective_thrust_n for item in result.loads
    ]
    expected_yaw = (
        -0.18 * 48.41 * port_thrust
        + 0.18 * 48.41 * starboard_thrust
    )

    assert port_thrust > starboard_thrust
    assert result.body_wrench.yaw_moment_nm == pytest.approx(expected_yaw)
    assert result.body_wrench.yaw_moment_nm < 0.0


def test_propeller_model_rejects_extrapolation_and_invalid_wake():
    station = PropellerStation("P1", -0.45, 0.0, 1.5)
    curve = _constant_curve()

    with pytest.raises(ValueError, match="outside curve domain"):
        evaluate_propeller_load(
            PropellerOperatingPoint(station, 1.0, 10.0, 0.0, 0.0),
            curve,
            water_density_kg_m3=1025.0,
            lpp_m=48.41,
        )

    with pytest.raises(ValueError, match="wake_fraction"):
        evaluate_propeller_load(
            PropellerOperatingPoint(station, 8.0, 3.0, 1.0, 0.0),
            curve,
            water_density_kg_m3=1025.0,
            lpp_m=48.41,
        )


def test_propulsion_loads_require_unique_stations_and_matching_curves():
    station = PropellerStation("P1", -0.45, 0.0, 1.5)
    operating = PropellerOperatingPoint(station, 8.0, 3.0, 0.2, 0.0)

    with pytest.raises(ValueError, match="missing open-water curve"):
        evaluate_propulsion_loads(
            [operating],
            curves={},
            water_density_kg_m3=1025.0,
            lpp_m=48.41,
        )

    with pytest.raises(ValueError, match="must be unique"):
        evaluate_propulsion_loads(
            [operating, operating],
            curves={"P1": _constant_curve()},
            water_density_kg_m3=1025.0,
            lpp_m=48.41,
        )
