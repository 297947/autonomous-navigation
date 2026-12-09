from pathlib import Path

import yaml

from scripts.build_target_vessel_design_envelope import build_report

BASIS_PATH = Path(
    "data/reference_vessels/target_cargo_1000t_design_basis/design_envelope.yaml"
)


def load_basis():
    return yaml.safe_load(BASIS_PATH.read_text(encoding="utf-8"))


def test_target_geometry_envelope_uses_displacement_mass_not_dwt():
    report = build_report(load_basis())

    assert report["target_displacement_mass_kg"] == 1_000_000.0
    assert report["target_displacement_volume_m3"] == 1_000_000.0 / 1025.0
    assert report["decisions"]["DWT_used_as_displacement"] is False
    assert report["decisions"]["executable_target_MMG_configuration_created"] is False


def test_viwa_650_shape_is_a_plausible_provisional_working_geometry():
    report = build_report(load_basis())
    working = report["working_geometry_candidate_result"]

    assert working["id"] == "viwa_650_dwt_shape"
    assert working["selected_working_geometry"] is True
    assert working["derived"]["Lpp_m"] == 51.5 * 0.94
    assert abs(working["derived"]["block_coefficient_Cb"] - 0.7464097226) < 1e-9
    assert working["derived"]["Cb_screen_status"] == "within_band"
    assert working["derived"]["all_sensitivity_cases_within_band"] is True
    assert working["MMG_coefficients_generated"] is False


def test_viwa_1000_dwt_long_shape_is_flagged_for_1000t_displacement():
    report = build_report(load_basis())
    scenario = next(
        item for item in report["scenarios"] if item["id"] == "viwa_1000_dwt_long_shape"
    )

    assert scenario["derived"]["Cb_screen_status"] == "outside_band"
    assert scenario["derived"]["block_coefficient_Cb"] < 0.45
    assert scenario["parameter_transfer_allowed"] is False


def test_registered_1002_dwt_entry_is_only_a_shape_anchor():
    report = build_report(load_basis())
    scenario = next(
        item
        for item in report["scenarios"]
        if item["id"] == "registry_1002_dwt_shape_anchor"
    )

    assert scenario["reported_dimensions"]["dwt_t"] == 1002
    assert 0.45 <= scenario["derived"]["block_coefficient_Cb"] <= 0.85
    assert scenario["parameter_transfer_allowed"] is False


def test_invalid_lpp_ratio_is_rejected():
    basis = load_basis()
    basis["scenarios"][0]["assumptions"]["lpp_to_reported_length_ratio"] = 0.80

    try:
        build_report(basis)
    except ValueError as exc:
        assert "outside the declared 0.90-0.97 range" in str(exc)
    else:
        raise AssertionError("out-of-range Lpp/length ratio must be rejected")
