from types import SimpleNamespace

import numpy as np
import pytest

from shipnav.schemas.navigation import ShipState
from shipnav.ship_model.shipmmg_adapter import ShipMMGAdapter


def test_shipmmg_adapter_maps_integrator_output():
    calls = {}

    def fake_simulate(**kwargs):
        calls.update(kwargs)
        return SimpleNamespace(
            success=True,
            y=np.asarray([[5.0], [0.1], [0.02], [101.0], [202.0], [0.3], [0.0], [3.0]]),
        )

    adapter = ShipMMGAdapter(
        basic_params=object(),
        maneuvering_params=object(),
        coordinate_convention="enu",
        simulate_fn=fake_simulate,
    )
    initial = ShipState(
        x_m=100.0, y_m=200.0, heading_rad=0.2,
        surge_mps=4.0, sway_mps=0.0, yaw_rate_radps=0.0,
    )
    result = adapter.step(initial, 0.1, 3.0, 2.0)
    assert calls["time_list"] == [0.0, 2.0]
    assert calls["δ_list"] == [0.1, 0.1]
    assert result.x_m == 101.0
    assert result.y_m == 202.0
    assert result.surge_mps == 5.0
    assert result.heading_rad == 0.3


def test_shipmmg_rejects_environment_forcing():
    adapter = ShipMMGAdapter(object(), object(), coordinate_convention="enu", simulate_fn=lambda **kwargs: None)
    state = ShipState(
        x_m=0, y_m=0, heading_rad=0, surge_mps=0, sway_mps=0, yaw_rate_radps=0
    )
    with pytest.raises(NotImplementedError):
        adapter.step(state, 0.0, 1.0, 1.0, environment={"wind": 5})


def test_shipmmg_ne_convention_maps_project_enu_state_and_rudder():
    calls = {}

    def fake_simulate(**kwargs):
        calls.update(kwargs)
        return SimpleNamespace(
            success=True,
            y=np.asarray([[5.0], [-0.1], [-0.02], [202.0], [101.0], [0.0], [0.0], [3.0]]),
        )

    adapter = ShipMMGAdapter(
        basic_params=object(),
        maneuvering_params=object(),
        coordinate_convention="ne",
        simulate_fn=fake_simulate,
    )
    initial = ShipState(
        x_m=100.0, y_m=200.0, heading_rad=np.pi / 2,
        surge_mps=4.0, sway_mps=0.1, yaw_rate_radps=0.02,
    )
    result = adapter.step(initial, rudder_angle_rad=0.1, propeller_rps=3.0, time_step_s=1.0)
    assert calls["x0"] == 200.0
    assert calls["y0"] == 100.0
    assert calls["ψ0"] == pytest.approx(0.0)
    assert calls["v0"] == pytest.approx(-0.1)
    assert calls["r0"] == pytest.approx(-0.02)
    assert calls["δ_list"] == pytest.approx([-0.1, -0.1])
    assert result.x_m == pytest.approx(101.0)
    assert result.y_m == pytest.approx(202.0)
    assert result.sway_mps == pytest.approx(0.1)
    assert result.yaw_rate_radps == pytest.approx(0.02)


def test_shipmmg_defaults_to_project_enu_convention():
    adapter = ShipMMGAdapter(object(), object(), simulate_fn=lambda **kwargs: None)
    assert adapter.coordinate_convention == "enu"


def test_shipmmg_adapter_rejects_non_finite_integrator_output():
    def fake_simulate(**kwargs):
        return SimpleNamespace(
            success=True,
            y=np.asarray([[5.0], [0.1], [0.02], [np.nan], [202.0], [0.3]]),
            t=np.asarray([1.0]),
        )

    adapter = ShipMMGAdapter(
        basic_params=object(),
        maneuvering_params=object(),
        coordinate_convention="enu",
        simulate_fn=fake_simulate,
    )
    initial = ShipState(
        x_m=0.0, y_m=0.0, heading_rad=0.0,
        surge_mps=4.0, sway_mps=0.0, yaw_rate_radps=0.0,
    )
    with pytest.raises(RuntimeError, match="non-finite final state"):
        adapter.step(initial, 0.0, 3.0, 1.0)


def test_shipmmg_adapter_rejects_integration_that_did_not_reach_endpoint():
    def fake_simulate(**kwargs):
        return SimpleNamespace(
            success=True,
            y=np.asarray([[5.0], [0.1], [0.02], [1.0], [2.0], [0.3]]),
            t=np.asarray([0.5]),
        )

    adapter = ShipMMGAdapter(
        basic_params=object(),
        maneuvering_params=object(),
        coordinate_convention="enu",
        simulate_fn=fake_simulate,
    )
    initial = ShipState(
        x_m=0.0, y_m=0.0, heading_rad=0.0,
        surge_mps=4.0, sway_mps=0.0, yaw_rate_radps=0.0,
    )
    with pytest.raises(RuntimeError, match="did not reach the requested time step"):
        adapter.step(initial, 0.0, 3.0, 1.0)
