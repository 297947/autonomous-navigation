from pathlib import Path

import yaml


def test_nawigator_n7_ledger_is_non_executable_and_preserves_conflicts():
    path = Path("data/reference_vessels/nawigator_xxi_n7/parameter_audit.yaml")
    ledger = yaml.safe_load(path.read_text(encoding="utf-8"))

    assert ledger["reference_vessel_id"] == "nawigator_xxi_n7"
    assert ledger["executable_shipmmg_configuration"] is False
    assert ledger["usage_status"] == "literature_reference_only_not_thesis_target"
    assert len(ledger["n7_hull_derivatives"]["values"]) == 16

    lpp = ledger["principal_particulars"]["Lpp_m"]
    assert lpp["status"] == "unresolved_conflict"
    assert {item["value"] for item in lpp["values"]} == {54.13, 56.85}

    pitch = ledger["propulsion_and_rudder"]["propeller_pitch_ratio"]
    assert pitch["status"] == "unresolved_conflict"
    assert {item["value"] for item in pitch["values"]} == {0.924, 0.942}

    assert any(
        "C_2_beta_P_negative" in item
        for item in ledger["n7_rudder_propeller_interaction"]["unresolved"]
    )
    assert ledger["full_scale_validation"]["raw_time_history"]["available_as_public_download"] is False
