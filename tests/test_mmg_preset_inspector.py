import json
import sys
from dataclasses import dataclass
from types import ModuleType, SimpleNamespace

import numpy as np

from scripts.inspect_mmg_preset import main


@dataclass
class FakeVessel:
    Lpp: float = 320.0
    B: float = 58.0
    d: float = 20.8
    displ: float = 312600.0
    rho: float = 1030.0
    D_p: float = 9.86
    A_R: float = 112.5
    x_G: float = 11.2


class FakeBackend:
    def __init__(self):
        self.vessel = FakeVessel()

    def nps_from_u(self, speed):
        return 0.85

    def dynamics(self, **kwargs):
        assert kwargs["nps"] == 0.85
        return np.asarray([1e-5, 0.0, 0.0])


def test_inspector_writes_preset_parameters_and_equilibrium_estimate(monkeypatch, tmp_path):
    fake_package = ModuleType("pymaneuvering")
    fake_package.VTYPE = SimpleNamespace(KVLCC2_FULL="full", KVLCC2_L64="model")
    fake_package.Vessel = lambda new_from: FakeBackend()
    monkeypatch.setitem(sys.modules, "pymaneuvering", fake_package)

    output = tmp_path / "kvlcc2.json"
    monkeypatch.setattr(
        sys,
        "argv",
        [
            "inspect_mmg_preset.py",
            "--preset",
            "KVLCC2_FULL",
            "--speed-mps",
            "7.5",
            "--output",
            str(output),
        ],
    )
    assert main() == 0
    raw = output.read_text(encoding="utf-8")
    assert raw.endswith("\n")
    result = json.loads(raw)
    assert result["preset"] == "KVLCC2_FULL"
    assert result["principal_particulars"]["Lpp"] == 320.0
    assert result["calm_water_equilibrium_estimate"]["estimated_propeller_rps"] == 0.85
    assert result["calm_water_equilibrium_estimate"]["surge_acceleration_residual_mps2"] == 1e-5
    assert result["pymaneuvering_rudder_arm_assumption"]["x_R_over_Lpp"] == -0.5


def test_inspector_rejects_invalid_speed(monkeypatch):
    monkeypatch.setattr(
        sys,
        "argv",
        ["inspect_mmg_preset.py", "--preset", "KVLCC2_FULL", "--speed-mps", "nan"],
    )
    try:
        main()
    except SystemExit as exc:
        assert exc.code == 2
    else:
        raise AssertionError("Invalid speed should cause argparse to exit.")
