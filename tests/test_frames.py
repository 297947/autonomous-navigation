import math

import pytest

from shipnav.ship_model.frames import (
    colav_state_to_enu,
    enu_body_state_to_ne,
    enu_heading_to_ne,
    enu_position_to_ne,
    ne_body_state_to_enu,
    ne_heading_to_enu,
    ne_position_to_enu,
)


def test_position_round_trip():
    assert enu_position_to_ne(12.0, 34.0) == (34.0, 12.0)
    assert ne_position_to_enu(34.0, 12.0) == (12.0, 34.0)


def test_heading_round_trip():
    for heading in [0.0, math.pi / 4, math.pi, 3 * math.pi / 2]:
        converted = ne_heading_to_enu(enu_heading_to_ne(heading))
        assert converted == pytest.approx(heading % (2 * math.pi))


def test_body_sign_round_trip():
    ne = enu_body_state_to_ne(4.0, 0.3, 0.02)
    assert ne == (4.0, -0.3, -0.02)
    assert ne_body_state_to_enu(*ne) == pytest.approx((4.0, 0.3, 0.02))


def test_colav_state_conversion():
    state = colav_state_to_enu([100.0, 200.0, 0.0, 5.0, 0.2, 0.01])
    assert state.x_m == 200.0
    assert state.y_m == 100.0
    assert state.heading_rad == pytest.approx(math.pi / 2)
    assert state.sway_mps == pytest.approx(-0.2)
    assert state.yaw_rate_radps == pytest.approx(-0.01)
