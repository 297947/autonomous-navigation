"""P6.1/2 regressions. The base project can still run without CasADi."""

from dataclasses import replace

import numpy as np
import pytest

from scripts.run_p510_cargo import prepare, scenarios
from shipnav.ship_model.mmg_single_screw import PropellerWakeLaw
from shipnav.ship_model.model_factory import create_dynamics_model

pytest.importorskip("casadi")
from scripts.run_p62_mmg import check_domain, run  # noqa: E402
from shipnav.ship_model.mmg_symbolic import build_symbolic_mmg  # noqa: E402


@pytest.fixture
def model():
    return create_dynamics_model(prepare(*next(scenarios())).profile)


def test_cargo_grid():
    report = run()
    assert len(report["cases"]) == 6
    assert sum(case["points"] for case in report["cases"].values()) == 486


@pytest.mark.parametrize("kind", ["gaussian", "mmg_c1c2"])
@pytest.mark.parametrize("basis", ["sin_beta", "beta"])
def test_other_laws(model, kind, basis):
    model.lateral_basis = basis
    model.mass_properties = replace(model.mass_properties, x_g_m=-1.5)
    model.propeller = replace(
        model.propeller,
        station=replace(model.propeller.station, y_over_lpp=0.015),
        wake_law=PropellerWakeLaw(
            kind, 0.4, c1_positive=2, c2_positive=1.1, c1_negative=1, c2_negative=0.8
        ),
    )
    graph = build_symbolic_mmg(model)
    for v in (-0.3, 0.3):
        x = (0, 0, 1, 4.5, v, 0.004)
        dx, _, g = graph.rhs(x, [0.2, 2.5], graph.parameters(model))
        check_domain(g)
        np.testing.assert_allclose(
            dx.full().ravel(), model._derivative(x, 0.2, 2.5), atol=1e-11, rtol=0
        )


def test_no_silent_rebinding(model):
    graph = build_symbolic_mmg(model)
    model.lateral_basis = "sin_beta"
    with pytest.raises(ValueError, match="rebuild"):
        graph.parameters(model)
    with pytest.raises(TypeError):
        build_symbolic_mmg(None)


@pytest.mark.parametrize("u,n", [(0, 2), (-2, 2), (7.1, 2), (0.49, 2), (4, 0), (4, -1), (4, 0.01)])
def test_invalid_domain(model, u, n):
    graph = build_symbolic_mmg(model)
    x = (0, 0, 0, u, 0, 0)
    with pytest.raises(ValueError):
        model._derivative(x, 0, n)
    with pytest.raises(ValueError):
        check_domain(graph.rhs(x, [0, n], graph.parameters(model))[2])


def test_stage_domain(model):
    graph = build_symbolic_mmg(model)
    p = graph.parameters(model)
    x = [0, 0, 0, 7, 0, 0]
    check_domain(graph.rhs(x, [0, 6], p)[2])
    with pytest.raises(ValueError):
        check_domain(graph.step(x, [0, 6], p, 0.25)[1])
    with pytest.raises(ValueError):
        check_domain(graph.step(x, [0, 6], p, 0)[1])
