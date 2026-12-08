from pathlib import Path

import yaml

from scripts.validate_nawigator_n7_readiness import (
    SHIPMMG_BASIC_FIELDS,
    SHIPMMG_MANEUVERING_FIELDS,
    audit_nawigator_n7,
)


def _load_ledger():
    path = Path("data/reference_vessels/nawigator_xxi_n7/parameter_audit.yaml")
    return yaml.safe_load(path.read_text(encoding="utf-8"))


def test_n7_readiness_is_fail_closed_and_never_generates_executable_config():
    report = audit_nawigator_n7(_load_ledger())

    assert report["ledger_valid"] is True
    assert report["status"] == "blocked_exact_reproduction"
    assert report["executable_configuration_generated"] is False
    assert report["exact_stock_shipmmg_reproduction_ready"] is False
    assert report["thesis_target_vessel"] is False
    assert report["n7_hull_derivative_coverage"] == {
        "present": 16,
        "required": 16,
        "complete": True,
    }
    assert report["shipmmg_basic_field_mapping"]["field_count"] == 25
    assert report["shipmmg_maneuvering_field_count"] == 20
    assert len(SHIPMMG_BASIC_FIELDS) == 25
    assert len(SHIPMMG_MANEUVERING_FIELDS) == 20
    assert any("R0=-0.0138" in blocker for blocker in report["blockers"])
    assert any("Gaussian wake-fraction" in blocker for blocker in report["blockers"])
    assert any("dynamic CPP pitch" in blocker for blocker in report["blockers"])


def test_n7_readiness_rejects_a_ledger_that_claims_to_be_executable():
    ledger = _load_ledger()
    ledger["executable_shipmmg_configuration"] = True

    report = audit_nawigator_n7(ledger)

    assert report["ledger_valid"] is False
    assert report["status"] == "invalid_ledger"
    assert any("must remain non-executable" in error for error in report["errors"])


def test_n7_readiness_rejects_missing_or_misnamed_hull_derivatives():
    ledger = _load_ledger()
    del ledger["n7_hull_derivatives"]["values"]["X_vvvv"]

    report = audit_nawigator_n7(ledger)

    assert report["ledger_valid"] is False
    assert any("missing N7 hull derivatives" in error for error in report["errors"])


def test_n7_readiness_preserves_the_published_lpp_and_pitch_conflicts():
    ledger = _load_ledger()
    ledger["principal_particulars"]["Lpp_m"]["values"] = [
        {"value": 55.0, "source_id": "test"}
    ]

    report = audit_nawigator_n7(ledger)

    assert report["ledger_valid"] is False
    assert any("54.13 m and 56.85 m" in error for error in report["errors"])
