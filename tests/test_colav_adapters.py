import numpy as np
import pytest

from shipnav.schemas.navigation import ShipState
from shipnav.simulation.colav_model import PymaneuveringColavModel
from shipnav.simulation.colav_planner import ColavPlannerAdapter


class FakeDynamicsBackend:
    def dynamics(self, **kwargs):
        return np.asarray([0.1, 0.2, 0.3])


class FakePlanner:
    def solve(self, own_state, reference_path, reference_speeds_mps, target_ships, horizon_s, time_step_s, environment=None):
        assert len(reference_path) == 2
        assert reference_speeds_mps == [5.0, 5.0]
        assert len(target_ships) == 1
        assert target_ships[0].length_m == pytest.approx(100.0)
        assert target_ships[0].beam_m == pytest.approx(20.0)
        assert target_ships[0].covariance == np.eye(4).tolist()
        return [
            ShipState(
                x_m=201.0, y_m=101.0, heading_rad=np.pi / 2,
                surge_mps=5.1, sway_mps=0.1, yaw_rate_radps=0.02,
            ),
            ShipState(
                x_m=202.0, y_m=102.0, heading_rad=np.pi / 2,
                surge_mps=5.2, sway_mps=0.2, yaw_rate_radps=0.03,
            ),
        ]


def test_pymaneuvering_colav_model_contract():
    model = PymaneuveringColavModel(
        FakeDynamicsBackend(),
        rudder_limit_rad=0.5,
        propeller_rps_min=0.0,
        propeller_rps_max=10.0,
    )
    derivative = model.dynamics(
        np.asarray([10.0, 20.0, 0.0, 4.0, 0.0, 0.0]),
        np.asarray([0.1, 3.0]),
    )
    assert derivative == pytest.approx([4.0, 0.0, 0.0, 0.1, 0.2, 0.3])
    lower_u, upper_u, lower_x, upper_x = model.bounds()
    assert lower_u.shape == (2,)
    assert upper_u.shape == (2,)
    assert lower_x.shape == (6,)
    assert upper_x.shape == (6,)


def test_colav_planner_adapter_returns_9_by_n_ne_trajectory():
    adapter = ColavPlannerAdapter(FakePlanner(), horizon_s=10.0, time_step_s=1.0)
    output = adapter.plan(
        t=0.0,
        waypoints=np.asarray([[100.0, 110.0], [200.0, 210.0]]),
        speed_plan=np.asarray([5.0, 5.0]),
        ownship_state=np.asarray([100.0, 200.0, 0.0, 5.0, -0.1, -0.01]),
        do_list=[
            (7, np.asarray([300.0, 400.0, 2.0, 1.0]), np.eye(4), 100.0, 20.0)
        ],
    )
    assert output.shape == (9, 2)
    assert output[0, 0] == 101.0
    assert output[1, 0] == 201.0
    assert output[2, 0] == pytest.approx(0.0)
    assert output[4, 0] == pytest.approx(-0.1)
    assert adapter.get_current_plan().shape == (9, 2)


def test_colav_planner_adapter_passes_environment_to_mpc_planner():
    from types import SimpleNamespace

    class EnvironmentAwarePlanner(FakePlanner):
        def solve(self, own_state, reference_path, reference_speeds_mps, target_ships,
                  horizon_s, time_step_s, environment=None):
            assert environment.wind_speed_mps == pytest.approx(8.0)
            assert environment.wind_direction_enu_rad == pytest.approx(np.pi / 2)
            assert environment.current_speed_mps == pytest.approx(0.4)
            return super().solve(
                own_state, reference_path, reference_speeds_mps, target_ships,
                horizon_s, time_step_s, environment=environment,
            )

    adapter = ColavPlannerAdapter(EnvironmentAwarePlanner(), horizon_s=10.0, time_step_s=1.0)
    adapter.plan(
        t=0.0,
        waypoints=np.asarray([[100.0, 110.0], [200.0, 210.0]]),
        speed_plan=np.asarray([5.0, 5.0]),
        ownship_state=np.asarray([100.0, 200.0, 0.0, 5.0, -0.1, -0.01]),
        do_list=[(7, np.asarray([300.0, 400.0, 2.0, 1.0]), np.eye(4), 100.0, 20.0)],
        w=SimpleNamespace(
            wind={"speed": 8.0, "direction": 0.0},
            currents={"speed": 0.4, "direction": 0.2},
        ),
    )


def test_pymaneuvering_colav_model_uses_colav_disturbance_data():
    from types import SimpleNamespace

    class CapturingBackend(FakeDynamicsBackend):
        def __init__(self):
            self.kwargs = None

        def dynamics(self, **kwargs):
            self.kwargs = kwargs
            return np.asarray([0.1, 0.2, 0.3])

    backend = CapturingBackend()
    model = PymaneuveringColavModel(
        backend, rudder_limit_rad=0.5, propeller_rps_min=0.0, propeller_rps_max=10.0
    )
    model.dynamics(
        np.asarray([10.0, 20.0, 0.0, 4.0, 0.0, 0.0]),
        np.asarray([0.1, 3.0]),
        w=SimpleNamespace(
            wind={"speed": 8.0, "direction": 0.3},
            currents={"speed": 0.5, "direction": -0.2},
        ),
    )
    assert backend.kwargs["w_vel"] == 8.0
    assert backend.kwargs["beta_w"] == pytest.approx(0.3)
    assert backend.kwargs["fl_vel"] == 0.5
    assert backend.kwargs["fl_psi"] == pytest.approx(-0.2)



def test_colav_controller_heading_error_sign_and_actuator_limits():
    from shipnav.simulation.colav_controller import PymaneuveringColavController

    class FakeControlBackend:
        def nps_from_u(self, speed):
            return float(speed) * 0.5

    controller = PymaneuveringColavController(
        FakeControlBackend(),
        rudder_limit_rad=0.4,
        propeller_rps_min=0.0,
        propeller_rps_max=4.0,
        heading_kp=0.8,
        yaw_rate_kd=1.5,
        speed_kp=0.0,
        speed_ki=0.0,
    )
    references = np.zeros(9)
    references[2] = 0.5
    references[3] = 4.0
    state = np.zeros(6)
    positive_turn = controller.compute_inputs(references, state, 0.5)
    assert positive_turn[0] == pytest.approx(0.4)
    assert positive_turn[1] == pytest.approx(2.0)

    references[2] = -0.5
    negative_turn = controller.compute_inputs(references, state, 0.5)
    assert negative_turn[0] == pytest.approx(-0.4)
    assert negative_turn[1] == pytest.approx(2.0)


def test_colav_controller_rejects_non_finite_reference_state():
    from shipnav.simulation.colav_controller import PymaneuveringColavController

    class FakeControlBackend:
        def nps_from_u(self, speed):
            return 2.0

    controller = PymaneuveringColavController(
        FakeControlBackend(),
        rudder_limit_rad=0.4,
        propeller_rps_min=0.0,
        propeller_rps_max=4.0,
    )
    references = np.zeros(9)
    references[2] = np.nan
    with pytest.raises(ValueError, match="finite"):
        controller.compute_inputs(references, np.zeros(6), 0.5)
