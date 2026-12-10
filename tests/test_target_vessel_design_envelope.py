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
    assert working["source_vessel_DWT_compatibility"]["status"] == (
        "DWT_below_target_displacement_possible_but_unconfirmed"
    )
    assert working["source_vessel_DWT_compatibility"][
        "same_source_vessel_can_have_target_displacement"
    ] is True
    assert working["MMG_coefficients_generated"] is False


def test_viwa_1000_dwt_long_shape_is_flagged_for_1000t_displacement():
    report = build_report(load_basis())
    scenario = next(
        item for item in report["scenarios"] if item["id"] == "viwa_1000_dwt_long_shape"
    )

    assert scenario["derived"]["Cb_screen_status"] == "outside_band"
    assert scenario["derived"]["block_coefficient_Cb"] < 0.45
    assert scenario["source_vessel_DWT_compatibility"][
        "same_source_vessel_can_have_target_displacement"
    ] is False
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
    assert scenario["source_vessel_DWT_compatibility"]["status"] == (
        "source_vessel_physically_incompatible_with_target_displacement"
    )
    assert scenario["source_vessel_DWT_compatibility"][
        "same_source_vessel_can_have_target_displacement"
    ] is False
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


def test_jica_operating_references_are_preserved_without_selecting_propulsion_architecture():
    report = build_report(load_basis())
    references = report["source_vessel_operating_references"]
    named = next(
        item
        for item in references
        if item["id"] == "minh_tuan_02_trung_nghia_02_imo_8954178"
    )
    ninh_binh = next(
        item
        for item in references
        if item["id"] == "ninh_binh_port_sea_river_1000_dwt"
    )

    assert named["identity"]["IMO"] == 8954178
    assert named["reported_particulars"]["dwt_t"] == 1002
    assert named["reported_particulars"]["speed_kn"] == 9.2
    assert named["derived"]["total_reported_power_kW"] == 300.08349
    assert named["propulsion_uncertainty"]["propeller_count"] is None

    assert ninh_binh["reported_particulars"]["engines"] == 2
    assert ninh_binh["derived"]["total_reported_power_kW"] == 330.9744375
    assert ninh_binh["propulsion_uncertainty"]["propeller_count"] is None

    envelope = report["operating_reference_envelope"]
    assert envelope["speed_kn"]["min"] == 8.8
    assert envelope["speed_kn"]["max"] == 10.0
    assert report["decisions"]["propulsion_architecture_selected"] is False


def test_quang_vinh_operating_point_extends_speed_reference_envelope():
    report = build_report(load_basis())
    quang_vinh = next(
        item
        for item in report["source_vessel_operating_references"]
        if item["id"] == "quang_vinh_07_1046_dwt"
    )

    assert quang_vinh["reported_particulars"]["dwt_t"] == 1046
    assert quang_vinh["reported_particulars"]["speed_kn"] == 10.0
    assert quang_vinh["derived"]["total_reported_power_kW"] == 300.08349
    assert report["operating_reference_envelope"]["speed_kn"]["max"] == 10.0
