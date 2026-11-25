from types import SimpleNamespace

import pytest

from shipnav.simulation.disturbances import (
    colav_disturbance_to_environment_state,
    colav_disturbance_to_pymaneuvering,
)
from shipnav.ship_model.frames import ne_heading_to_enu


def test_colav_disturbance_converts_ne_directions_to_project_enu():
    disturbance = SimpleNamespace(
        wind={"speed": 8.0, "direction": 0.0},
        currents={"speed": 0.5, "direction": 1.5707963267948966},
    )
    env = colav_disturbance_to_environment_state(disturbance)
    assert env.wind_speed_mps == pytest.approx(8.0)
    assert env.wind_direction_enu_rad == pytest.approx(ne_heading_to_enu(0.0))
    assert env.current_speed_mps == pytest.approx(0.5)
    assert env.current_direction_enu_rad == pytest.approx(ne_heading_to_enu(1.5707963267948966))


def test_colav_disturbance_passes_ne_directions_to_pymaneuvering():
    disturbance = SimpleNamespace(
        wind={"speed": 8.0, "direction": 0.2},
        currents={"speed": 0.5, "direction": -0.3},
    )
    env = colav_disturbance_to_pymaneuvering(disturbance, water_depth_m=30.0)
    assert env.water_depth_m == 30.0
    assert env.w_vel_mps == 8.0
    assert env.beta_w_rad == 0.2
    assert env.fl_vel_mps == 0.5
    assert env.fl_psi_rad == -0.3


def test_colav_disturbance_none_is_none():
    assert colav_disturbance_to_environment_state(None) is None
    assert colav_disturbance_to_pymaneuvering(None) is None
