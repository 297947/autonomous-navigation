from types import SimpleNamespace

import numpy as np
import pytest

from shipnav.simulation.colav_controller import PymaneuveringColavController
from shipnav.simulation.colav_model import ColavShipModelParams, PymaneuveringColavModel


class FakeMMGBackend:
    def __init__(self):
        self.vessel = SimpleNamespace(Lpp=320.0, B=58.0, d=20.8)

    def dynamics(self, **kwargs):
        return np.asarray([0.0, 0.0, 0.0])

    def pstep(self, **kwargs):
        return [kwargs["X"][0], kwargs["X"][1], kwargs["X"][2]], [kwargs["pos"][0], kwargs["pos"][1], kwargs["psi"]]

    def nps_from_u(self, surge_mps):
        return 0.5 * surge_mps


def test_colav_controller_outputs_bounded_rudder_and_propeller_speed():
    controller = PymaneuveringColavController(
        FakeMMGBackend(),
        rudder_limit_rad=0.2,
        propeller_rps_min=0.5,
        propeller_rps_max=4.0,
        heading_kp=1.0,
        yaw_rate_kd=0.0,
        speed_kp=0.2,
        speed_ki=0.0,
    )
    # COLAV state/ref convention is [N,E,psi_NE,u,v_starboard,r_clockwise,...].
    state = np.asarray([0.0, 0.0, 0.0, 4.0, 0.0, 0.0])
    refs = np.asarray([0.0, 0.0, 0.1, 5.0, 0.0, 0.0, 0.0, 0.0, 0.0])
    rudder, nps = controller.compute_inputs(refs, state, dt=1.0)
    assert rudder == pytest.approx(0.1)
    # Feedforward nps=2.5 plus 0.2*speed_error=0.2.
    assert nps == pytest.approx(2.7)


def test_colav_controller_uses_signed_shortest_heading_error():
    controller = PymaneuveringColavController(
        FakeMMGBackend(), rudder_limit_rad=0.3,
        propeller_rps_min=0.0, propeller_rps_max=5.0,
        heading_kp=1.0, yaw_rate_kd=0.0, speed_kp=0.0, speed_ki=0.0,
    )
    state = np.asarray([0.0, 0.0, 0.05, 4.0, 0.0, 0.0])
    refs = np.asarray([0.0, 0.0, 2.0 * np.pi - 0.05, 4.0, 0.0, 0.0, 0.0, 0.0, 0.0])
    rudder, _ = controller.compute_inputs(refs, state, dt=0.1)
    assert rudder == pytest.approx(-0.1)


def test_colav_model_from_adapter_exposes_required_ship_metadata():
    from shipnav.ship_model.pymaneuvering_adapter import PymaneuveringAdapter

    adapter = PymaneuveringAdapter(vessel=FakeMMGBackend())
    model = PymaneuveringColavModel.from_adapter(
        adapter,
        rudder_limit_rad=0.5,
        propeller_rps_min=0.0,
        propeller_rps_max=10.0,
        max_speed_mps=8.0,
        max_turn_rate_radps=0.05,
    )
    assert model.params == ColavShipModelParams(
        length=320.0, width=58.0, draft=20.8,
        U_min=0.0, U_max=8.0, r_max=0.05,
    )
    assert model.dims == (6, 2)
    _, _, lbx, ubx = model.bounds()
    assert lbx[3] == -8.0
    assert ubx[5] == 0.05


def test_colav_controller_damps_yaw_rate_relative_to_reference():
    controller = PymaneuveringColavController(
        FakeMMGBackend(), rudder_limit_rad=0.3,
        propeller_rps_min=0.0, propeller_rps_max=5.0,
        heading_kp=0.0, yaw_rate_kd=2.0, speed_kp=0.0, speed_ki=0.0,
    )
    state = np.asarray([0.0, 0.0, 0.0, 4.0, 0.0, 0.1])
    refs = np.asarray([0.0, 0.0, 0.0, 4.0, 0.0, 0.05, 0.0, 0.0, 0.0])
    rudder, _ = controller.compute_inputs(refs, state, dt=0.1)
    assert rudder == pytest.approx(-0.1)
