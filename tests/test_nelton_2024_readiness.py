from pathlib import Path

import yaml

from scripts.validate_nelton_2024_readiness import (
    REQUIRED_HULL_DERIVATIVES,
    audit_nelton_2024,
)

LEDGER_PATH = Path("data/reference_vessels/nelton_2024/parameter_audit.yaml")


def load_ledger():
    return yaml.safe_load(LEDGER_PATH.read_text(encoding="utf-8"))


def test_nelton_readiness_is_valid_ledger_but_exact_reproduction_is_blocked():
    report = audit_nelton_2024(load_ledger())

    assert report["ledger_valid"] is True
    assert report["status"] == "blocked_exact_reproduction"
    assert report["executable_configuration_generated"] is False
    assert report["exact_stock_shipmmg_reproduction_ready"] is False
    assert report["thesis_target_vessel"] is False
    assert report["hull_derivative_coverage"] == {
        "present": 16,
        "required": 16,
        "complete": True,
        "basis": "beta_and_r_prime",
    }
    assert len(REQUIRED_HULL_DERIVATIVES) == 16


def test_nelton_readiness_requires_all_sixteen_hull_derivatives():
    ledger = load_ledger()
    del ledger["hull_derivatives"]["values"]["X_beta_beta"]

    report = audit_nelton_2024(ledger)

    assert report["ledger_valid"] is False
    assert any("missing published hull derivatives" in error for error in report["errors"])


def test_nelton_readiness_rejects_a_ledger_claiming_to_be_executable():
    ledger = load_ledger()
    ledger["executable_shipmmg_configuration"] = True

    report = audit_nelton_2024(ledger)

    assert report["ledger_valid"] is False
    assert any("must remain non-executable" in error for error in report["errors"])


def test_nelton_model_test_lrudder_position_must_not_be_filled_from_cfd():
    ledger = load_ledger()
    ledger["propulsion_and_rudder"]["rudder"]["interaction_sets"]["model_test"][
        "l_R_prime"
    ] = {"status": "reported", "source_value": -0.82}

    report = audit_nelton_2024(ledger)

    assert report["ledger_valid"] is False
    assert any("do not copy the numerical value" in error for error in report["errors"])


def test_nelton_readiness_keeps_propeller_and_mass_gaps_explicit():
    report = audit_nelton_2024(load_ledger())

    assert report["propeller_open_water_KT_polynomial_complete"] is False
    assert report["model_displacement_mass_reported"] is False
    assert report["propeller_longitudinal_position_reported"] is False
    assert report["manoeuvring_scale_consistency_resolved"] is False
    assert any("five propeller open-water" in blocker for blocker in report["blockers"])
    assert any("model displacement mass" in blocker.lower() for blocker in report["blockers"])


def test_nelton_table5_is_not_misclassified_as_free_running_validation():
    ledger = load_ledger()
    ledger["published_manoeuvring_indices"]["not_free_running_measurements"] = False

    report = audit_nelton_2024(ledger)

    assert report["ledger_valid"] is False
    assert any(\n        "simulated predictions, not free-running trials" in error\n        for error in report["errors"]\n    )
