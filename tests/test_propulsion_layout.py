import pytest

from shipnav.ship_model.propulsion_layout import (
    BodyForceComponent,
    PropellerStation,
    PropulsionSteeringLayout,
    RudderStation,
    aggregate_body_forces,
)


def _single_screw_single_rudder():
    return PropulsionSteeringLayout(
        architecture_id="single_screw_single_rudder",
        propellers=(
            PropellerStation(
                station_id="P1",
                x_over_lpp=-0.45,
                y_over_lpp=0.0,
                diameter_m=2.0,
            ),
        ),
        rudders=(
            RudderStation(
                station_id="R1",
                x_over_lpp=-0.48,
                y_over_lpp=0.0,
                area_m2=4.0,
                max_angle_deg=35.0,
                max_rate_deg_s=2.5,
            ),
        ),
    )


def test_single_screw_single_rudder_layout_is_valid():
    layout = _single_screw_single_rudder()

    layout.validate()

    assert layout.propeller_count == 1
    assert layout.rudder_count == 1


def test_single_screw_twin_rudder_layout_is_valid():
    layout = PropulsionSteeringLayout(
        architecture_id="single_screw_twin_rudder",
        propellers=_single_screw_single_rudder().propellers,
        rudders=(
            RudderStation("R_port", -0.48, 0.12, 2.0, 35.0, 2.5),
            RudderStation("R_starboard", -0.48, -0.12, 2.0, 35.0, 2.5),
        ),
    )

    layout.validate()

    assert layout.propeller_count == 1
    assert layout.rudder_count == 2


def test_twin_screw_twin_rudder_layout_is_valid():
    layout = PropulsionSteeringLayout(
        architecture_id="twin_screw_twin_rudder",
        propellers=(
            PropellerStation("P_port", -0.45, 0.18, 1.8),
            PropellerStation("P_starboard", -0.45, -0.18, 1.8),
        ),
        rudders=(
            RudderStation("R_port", -0.48, 0.18, 1.8, 35.0, 2.5),
            RudderStation("R_starboard", -0.48, -0.18, 1.8, 35.0, 2.5),
        ),
    )

    layout.validate()

    assert layout.propeller_count == 2
    assert layout.rudder_count == 2


def test_equal_symmetric_propeller_thrust_has_no_differential_yaw_moment():
    wrench = aggregate_body_forces(
        (
            BodyForceComponent("P_port", -0.45, 0.18, 100_000.0, 0.0),
            BodyForceComponent("P_starboard", -0.45, -0.18, 100_000.0, 0.0),
        ),
        lpp_m=48.41,
    )

    assert wrench.force_x_n == 200_000.0
    assert wrench.force_y_n == 0.0
    assert wrench.yaw_moment_nm == 0.0


def test_differential_twin_screw_thrust_generates_expected_yaw_moment():
    wrench = aggregate_body_forces(
        (
            BodyForceComponent("P_port", -0.45, 0.18, 120_000.0, 0.0),
            BodyForceComponent("P_starboard", -0.45, -0.18, 80_000.0, 0.0),
        ),
        lpp_m=48.41,
    )

    expected = -0.18 * 48.41 * 120_000.0 + 0.18 * 48.41 * 80_000.0
    assert wrench.force_x_n == 200_000.0
    assert wrench.yaw_moment_nm == pytest.approx(expected)
    assert wrench.yaw_moment_nm < 0.0


def test_rudder_lateral_force_aggregation_includes_longitudinal_lever_arm():
    wrench = aggregate_body_forces(
        (
            BodyForceComponent("R_port", -0.48, 0.12, 0.0, 30_000.0),
            BodyForceComponent("R_starboard", -0.48, -0.12, 0.0, 30_000.0),
        ),
        lpp_m=48.41,
    )

    assert wrench.force_y_n == 60_000.0
    assert wrench.yaw_moment_nm == pytest.approx(
        2.0 * (-0.48 * 48.41 * 30_000.0)
    )


def test_layout_rejects_duplicate_actuator_ids():
    layout = PropulsionSteeringLayout(
        architecture_id="bad",
        propellers=(
            PropellerStation("P1", -0.45, 0.0, 2.0),
            PropellerStation("P1", -0.45, 0.0, 2.0),
        ),
        rudders=_single_screw_single_rudder().rudders,
    )

    with pytest.raises(ValueError, match="propeller station ids must be unique"):
        layout.validate()


def test_layout_rejects_nonpositive_rudder_rate():
    layout = PropulsionSteeringLayout(
        architecture_id="bad",
        propellers=_single_screw_single_rudder().propellers,
        rudders=(RudderStation("R1", -0.48, 0.0, 4.0, 35.0, 0.0),),
    )

    with pytest.raises(ValueError, match="max_rate_deg_s must be positive"):
        layout.validate()
