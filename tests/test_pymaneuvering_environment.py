import math

import pytest

from shipnav.ship_model.frames import enu_heading_to_ne
from shipnav.ship_model.pymaneuvering_adapter import PymaneuveringEnvironment


def test_environment_from_enu_converts_global_directions_to_ne():
    env = PymaneuveringEnvironment.from_enu(
        current_speed_mps=0.5,
        current_direction_enu_rad=0.0,
        wind_speed_mps=8.0,
        wind_direction_enu_rad=math.pi / 2,
    )
    assert env.fl_psi_rad == pytest.approx(enu_heading_to_ne(0.0))
    assert env.beta_w_rad == pytest.approx(enu_heading_to_ne(math.pi / 2))


def test_environment_from_enu_requires_direction_when_speed_given():
    with pytest.raises(ValueError, match="current_direction_enu_rad"):
        PymaneuveringEnvironment.from_enu(current_speed_mps=0.2)
