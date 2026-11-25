import sys
import types

from shipnav.ship_model.pymaneuvering_adapter import PymaneuveringAdapter


class FakeMMGBackend:
    def pstep(self, **kwargs):
        return [1.0, 0.0, 0.0], [0.0, 0.0, 0.0]


def test_from_custom_mmg_vessel_builds_upstream_backend(monkeypatch):
    calls = {}

    class FakeMMGVessel:
        def __init__(self, **kwargs):
            calls["parameters"] = kwargs

    class FakeMMGModel(FakeMMGBackend):
        def __init__(self, vessel):
            calls["vessel"] = vessel

    package = types.ModuleType("pymaneuvering")
    package.MMModel = FakeMMGModel
    package.MMGModel = FakeMMGModel
    package.MMGVessel = FakeMMGVessel
    monkeypatch.setitem(sys.modules, "pymaneuvering", package)

    adapter = PymaneuveringAdapter.from_custom_mmg_vessel({"Lpp": 200.0, "B": 32.0})
    assert isinstance(adapter, PymaneuveringAdapter)
    assert calls["parameters"] == {"Lpp": 200.0, "B": 32.0}
    assert isinstance(calls["vessel"], FakeMMGVessel)


def test_from_minimal_vessel_uses_upstream_calibrator(monkeypatch):
    calls = {}

    class FakeMinimalVessel:
        def __init__(self, **kwargs):
            calls["minimal_parameters"] = kwargs

    class FakeMMGModel(FakeMMGBackend):
        def __init__(self, vessel):
            calls["calibrated_vessel"] = vessel

    def fake_calibrate(vessel, rho):
        calls["rho"] = rho
        calls["calibrate_input"] = vessel
        return {"calibrated": True}

    package = types.ModuleType("pymaneuvering")
    package.__path__ = []
    utils_package = types.ModuleType("pymaneuvering.utils")
    utils_package.__path__ = []
    common_module = types.ModuleType("pymaneuvering.utils.common")
    common_module.MinimalVessel = FakeMinimalVessel
    mmg_package = types.ModuleType("pymaneuvering.mmg")
    mmg_package.__path__ = []
    dynamics_module = types.ModuleType("pymaneuvering.mmg.dynamics")
    dynamics_module.MMGModel = FakeMMGModel
    dynamics_module.calibrate = fake_calibrate

    monkeypatch.setitem(sys.modules, "pymaneuvering", package)
    monkeypatch.setitem(sys.modules, "pymaneuvering.utils", utils_package)
    monkeypatch.setitem(sys.modules, "pymaneuvering.utils.common", common_module)
    monkeypatch.setitem(sys.modules, "pymaneuvering.mmg", mmg_package)
    monkeypatch.setitem(sys.modules, "pymaneuvering.mmg.dynamics", dynamics_module)

    parameters = {
        "m": 1.0, "C_b": 0.8, "Lpp": 200.0, "B": 32.0, "d": 12.0,
        "eta": 0.7, "A_R": 80.0, "D_p": 7.0, "f_alpha": 2.5,
    }
    adapter = PymaneuveringAdapter.from_minimal_vessel(parameters, rho_kg_m3=1025.0)
    assert isinstance(adapter, PymaneuveringAdapter)
    assert calls["minimal_parameters"] == parameters
    assert calls["rho"] == 1025.0
    assert calls["calibrated_vessel"] == {"calibrated": True}


def test_from_minimal_vessel_rejects_interactive_missing_f_alpha(monkeypatch):
    package = types.ModuleType("pymaneuvering")
    package.__path__ = []
    utils_package = types.ModuleType("pymaneuvering.utils")
    utils_package.__path__ = []
    common_module = types.ModuleType("pymaneuvering.utils.common")
    common_module.MinimalVessel = lambda **kwargs: kwargs
    mmg_package = types.ModuleType("pymaneuvering.mmg")
    mmg_package.__path__ = []
    dynamics_module = types.ModuleType("pymaneuvering.mmg.dynamics")
    dynamics_module.MMGModel = object
    dynamics_module.calibrate = lambda *args, **kwargs: None

    monkeypatch.setitem(sys.modules, "pymaneuvering", package)
    monkeypatch.setitem(sys.modules, "pymaneuvering.utils", utils_package)
    monkeypatch.setitem(sys.modules, "pymaneuvering.utils.common", common_module)
    monkeypatch.setitem(sys.modules, "pymaneuvering.mmg", mmg_package)
    monkeypatch.setitem(sys.modules, "pymaneuvering.mmg.dynamics", dynamics_module)

    import pytest

    with pytest.raises(ValueError, match="f_alpha"):
        PymaneuveringAdapter.from_minimal_vessel({"Lpp": 200.0})
