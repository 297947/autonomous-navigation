import sys
from types import ModuleType, SimpleNamespace

import pytest

from shipnav.ship_model.shipmmg_adapter import ShipMMGAdapter


class CapturingDataclass:
    def __init__(self, **kwargs):
        self.__dict__.update(kwargs)


def make_pymaneuvering_vessel():
    return SimpleNamespace(
        C_b=0.810, Lpp=320.0, B=58.0, d=20.8, rho=1030.0, w_P0=0.35,
        displ=312600.0, x_G=11.2, x_P=-160.0, D_p=9.86,
        l_R=-0.710, eta=0.626, kappa=0.50, A_R=112.5,
        epsilon=1.09, t_R=0.387, t_P=0.220, x_H_dash=-0.464,
        a_H=0.312, A_Fw=1200.0, A_Lw=3600.0,
        R_0_dash=0.022,
        X_vv_dash=-0.040, X_vr_dash=0.002, X_rr_dash=0.011,
        X_vvvv_dash=0.771,
        Y_v_dash=-0.315, Y_r_dash=0.083, Y_vvv_dash=-1.607,
        Y_vvr_dash=0.379, Y_vrr_dash=-0.391, Y_rrr_dash=0.008,
        N_v_dash=-0.137, N_r_dash=-0.049, N_vvv_dash=-0.030,
        N_vvr_dash=-0.294, N_vrr_dash=0.055, N_rrr_dash=-0.013,
        m_x_dash=0.022, m_y_dash=0.223, J_z_dash=0.011,
        k_0=0.2931, k_1=-0.2753, k_2=-0.1359,
        C_1=2.0, C_2_plus=1.6, C_2_minus=1.1,
        J_slo=-0.5, J_int=0.4,
        gamma_R_plus=0.640, gamma_R_minus=0.395,
        gamma_R=None, f_alpha=2.747,
        A_R_Ld_em=None, delta_prop=None,
    )


def test_maps_same_pymaneuvering_particulars_into_shipmmg(monkeypatch):
    package = ModuleType("shipmmg")
    package.__path__ = []
    module = ModuleType("shipmmg.mmg_3dof")
    module.Mmg3DofBasicParams = CapturingDataclass
    module.Mmg3DofManeuveringParams = CapturingDataclass
    monkeypatch.setitem(sys.modules, "shipmmg", package)
    monkeypatch.setitem(sys.modules, "shipmmg.mmg_3dof", module)

    vessel = make_pymaneuvering_vessel()
    backend = SimpleNamespace(vessel=vessel)
    adapter = SimpleNamespace(backend=backend)

    result = ShipMMGAdapter.from_pymaneuvering_adapter(adapter, x_R_over_Lpp=-0.5)

    assert result.basic_params.L_pp == pytest.approx(320.0)
    assert result.basic_params.m == pytest.approx(312600.0 * 1030.0)
    assert result.basic_params.I_zG == pytest.approx(
        312600.0 * 1030.0 * (0.25 * 320.0) ** 2
    )
    assert result.basic_params.m_x == pytest.approx(
        0.022 * 0.5 * 1030.0 * 320.0**2 * 20.8
    )
    assert result.basic_params.x_R == pytest.approx(-160.0)
    assert any("x_R/Lpp=-0.5" in note for note in result.parameter_mapping_notes)
    assert result.basic_params.x_H == pytest.approx(-0.464 * 320.0)
    assert result.basic_params.x_P == pytest.approx(-0.5)
    assert result.rho_kg_m3 == pytest.approx(1030.0)
    assert any("C1/C2" in note for note in result.parameter_mapping_notes)
    assert any("Wind, current" in note for note in result.parameter_mapping_notes)
    assert result.coordinate_convention == "enu"


def test_mapping_rejects_missing_vessel_backend():
    with pytest.raises(TypeError, match="pymaneuvering MMG backend"):
        ShipMMGAdapter.from_pymaneuvering_adapter(SimpleNamespace(backend=None))



def test_mapping_requires_explicit_rudder_position(monkeypatch):
    package = ModuleType("shipmmg")
    package.__path__ = []
    module = ModuleType("shipmmg.mmg_3dof")
    module.Mmg3DofBasicParams = CapturingDataclass
    module.Mmg3DofManeuveringParams = CapturingDataclass
    monkeypatch.setitem(sys.modules, "shipmmg", package)
    monkeypatch.setitem(sys.modules, "shipmmg.mmg_3dof", module)
    adapter = SimpleNamespace(backend=SimpleNamespace(vessel=make_pymaneuvering_vessel()))
    with pytest.raises(ValueError, match="x_R_over_Lpp must be supplied explicitly"):
        ShipMMGAdapter.from_pymaneuvering_adapter(adapter)


def test_mapping_rejects_rudder_arm_that_pymaneuvering_cannot_represent(monkeypatch):
    package = ModuleType("shipmmg")
    package.__path__ = []
    module = ModuleType("shipmmg.mmg_3dof")
    module.Mmg3DofBasicParams = CapturingDataclass
    module.Mmg3DofManeuveringParams = CapturingDataclass
    monkeypatch.setitem(sys.modules, "shipmmg", package)
    monkeypatch.setitem(sys.modules, "shipmmg.mmg_3dof", module)
    adapter = SimpleNamespace(backend=SimpleNamespace(vessel=make_pymaneuvering_vessel()))
    with pytest.raises(ValueError, match="only supports x_R/Lpp=-0.5"):
        ShipMMGAdapter.from_pymaneuvering_adapter(adapter, x_R_over_Lpp=-0.42)
