import numpy as np
import pytest

from shipnav.schemas.navigation import ShipState
from shipnav.ship_model.pymaneuvering_adapter import (
    PymaneuveringAdapter,
    PymaneuveringEnvironment,
)


class FakePymaneuveringBackend:
    def __init__(self):
        self.kwargs = None

    def pstep(self, **kwargs):
        self.kwargs = kwargs
        return np.asarray([5.0, -0.2, -0.01]), np.asarray([120.0, 230.0, 0.0])


def test_pymaneuvering_adapter_converts_ne_and_body_signs():
    backend = FakePymaneuveringBackend()
    adapter = PymaneuveringAdapter(backend)
    state = ShipState(
        x_m=230.0,
        y_m=120.0,
        heading_rad=np.pi / 2,
        surge_mps=4.0,
        sway_mps=0.2,
        yaw_rate_radps=0.01,
    )
    result = adapter.step(state, 0.1, 3.0, 1.0)

    assert backend.kwargs["pos"] == (120.0, 230.0)
    assert backend.kwargs["psi"] == pytest.approx(0.0)
    assert backend.kwargs["delta"] == pytest.approx(-0.1)
    assert backend.kwargs["X"] == pytest.approx([4.0, -0.2, -0.01])
    assert result.x_m == pytest.approx(230.0)
    assert result.y_m == pytest.approx(120.0)
    assert result.sway_mps == pytest.approx(0.2)
    assert result.yaw_rate_radps == pytest.approx(0.01)


def test_environment_requires_current_direction():
    with pytest.raises(ValueError):
        PymaneuveringEnvironment(fl_vel_mps=0.5)


def test_environment_passes_upstream_keywords():
    backend = FakePymaneuveringBackend()
    adapter = PymaneuveringAdapter(backend)
    state = ShipState(
        x_m=0, y_m=0, heading_rad=0, surge_mps=2, sway_mps=0, yaw_rate_radps=0
    )
    env = PymaneuveringEnvironment(
        water_depth_m=20.0,
        fl_vel_mps=0.3,
        fl_psi_rad=1.2,
        w_vel_mps=4.0,
        beta_w_rad=2.0,
    )
    adapter.step(state, 0.0, 2.0, 0.5, environment=env)
    assert backend.kwargs["water_depth"] == 20.0
    assert backend.kwargs["fl_vel"] == 0.3
    assert backend.kwargs["fl_psi"] == 1.2
    assert backend.kwargs["w_vel"] == 4.0
    assert backend.kwargs["beta_w"] == 2.0


def test_pymaneuvering_requires_explicit_preset_or_backend():
    with pytest.raises(ValueError, match="Select an explicit benchmark preset"):
        PymaneuveringAdapter()


def test_environment_rejects_non_finite_direction():
    with pytest.raises(ValueError, match="Current direction"):
        PymaneuveringEnvironment(fl_vel_mps=0.2, fl_psi_rad=float("nan"))
    with pytest.raises(ValueError, match="Wind direction"):
        PymaneuveringEnvironment(w_vel_mps=1.0, beta_w_rad=float("inf"))


def test_pymaneuvering_adapter_rejects_non_finite_backend_output():
    class NonFiniteBackend(FakePymaneuveringBackend):
        def pstep(self, **kwargs):
            return np.asarray([5.0, 0.0, 0.0]), np.asarray([float("nan"), 0.0, 0.0])

    adapter = PymaneuveringAdapter(NonFiniteBackend())
    state = ShipState(
        x_m=0.0, y_m=0.0, heading_rad=0.0,
        surge_mps=2.0, sway_mps=0.0, yaw_rate_radps=0.0,
    )
    with pytest.raises(RuntimeError, match="non-finite state"):
        adapter.step(state, 0.0, 2.0, 1.0)


def test_pymaneuvering_adapter_rejects_wrong_environment_type():
    adapter = PymaneuveringAdapter(FakePymaneuveringBackend())
    state = ShipState(
        x_m=0.0, y_m=0.0, heading_rad=0.0,
        surge_mps=2.0, sway_mps=0.0, yaw_rate_radps=0.0,
    )
    with pytest.raises(TypeError, match="PymaneuveringEnvironment"):
        adapter.step(state, 0.0, 2.0, 1.0, environment={"wind": 1.0})



def test_from_preset_applies_audited_patch_before_import(monkeypatch):
    import sys
    from types import ModuleType, SimpleNamespace

    calls = []

    def apply_patch():
        calls.append("patched")

    monkeypatch.setattr(
        "shipnav.ship_model.pymaneuvering_adapter.apply_installed_pymaneuvering_patches",
        apply_patch,
    )
    module = ModuleType("pymaneuvering")

    class FakeVType:
        KVLCC2_L64 = "kvlcc2-l64"

    def fake_vessel(*, new_from):
        assert calls == ["patched"]
        assert new_from == "kvlcc2-l64"
        return FakePymaneuveringBackend()

    module.VTYPE = FakeVType
    module.Vessel = fake_vessel
    monkeypatch.setitem(sys.modules, "pymaneuvering", module)

    adapter = PymaneuveringAdapter.from_preset("KVLCC2_L64")
    assert calls == ["patched"]
    assert isinstance(adapter.backend, FakePymaneuveringBackend)
