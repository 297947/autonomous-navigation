from pathlib import Path

import pytest

from scripts.build_target_shallow_water_resistance_envelope import (
    build_target_report,
    select_median_holtrop_scenario,
)
from shipnav.ship_model.target_holtrop_scenarios import (
    DEFAULT_DESIGN_BASIS,
    load_target_geometry,
)

DESIGN_BASIS = Path(DEFAULT_DESIGN_BASIS)


def test_target_shallow_water_report_uses_existing_median_deep_water_scenario():
    geometry = load_target_geometry(DESIGN_BASIS)
    index, parameters, count = select_median_holtrop_scenario(geometry)

    assert count == 108
    assert 0 <= index < count
    assert parameters.lpp_m == pytest.approx(48.41)
    assert parameters.water_density_kg_m3 == pytest.approx(1025.0)


def test_target_shallow_water_report_keeps_freshwater_and_seawater_separate():
    report = build_target_report(DESIGN_BASIS)

    assert report["status"] == (
        "conditional_shallow_water_resistance_only_not_target_validation"
    )
    assert set(report["water_domains"]) == {
        "freshwater_inland_assumption",
        "seawater_coastal_assumption",
    }
    freshwater = report["water_domains"]["freshwater_inland_assumption"]
    seawater = report["water_domains"]["seawater_coastal_assumption"]
    assert freshwater["density_kg_m3"] == 1000.0
    assert seawater["density_kg_m3"] == 1025.0

    inland_scenarios = freshwater["envelope"]["scenarios"]
    coastal_scenarios = seawater["envelope"]["scenarios"]
    assert [item["h_over_t"] for item in inland_scenarios] == [
        19.3,
        4.0,
        3.0,
        2.0,
        1.5,
        1.2,
    ]
    assert freshwater["loading_condition"]["draft_m"] == pytest.approx(3.075)
    assert freshwater["loading_condition"]["displacement_volume_m3"] == pytest.approx(
        1000.0
    )
    assert seawater["loading_condition"]["draft_m"] == pytest.approx(3.0)
    assert seawater["loading_condition"]["displacement_volume_m3"] == pytest.approx(
        1_000_000.0 / 1025.0
    )
    assert freshwater["loading_condition"]["Cb"] == pytest.approx(
        seawater["loading_condition"]["Cb"]
    )
    assert inland_scenarios[-1]["water_depth_m"] == pytest.approx(3.69)
    assert coastal_scenarios[-1]["water_depth_m"] == pytest.approx(3.6)
    assert (
        freshwater["hydrostatic_density_adjustment"]["draft_change_percent"]
        == pytest.approx(2.5)
    )
    assert inland_scenarios[-1]["resistance_curve"][-1][
        "shallow_water_resistance_n"
    ] > 0.0
    assert coastal_scenarios[-1]["resistance_curve"][-1][
        "shallow_water_resistance_n"
    ] > 0.0


def test_target_shallow_water_report_does_not_claim_full_mmg_or_physical_validation():
    report = build_target_report(DESIGN_BASIS)

    assert report["target_vessel_parameter_file_updated"] is False
    assert report["target_vessel_physical_validation_claimed"] is False
    assert "does not modify MMG hull derivatives" in report["interpretation"]
