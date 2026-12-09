from pathlib import Path

import yaml

from scripts.validate_nelton_m1102_thesis_readiness import (
    REQUIRED_HULL_DERIVATIVES,
    audit_m1102_thesis,
)

LEDGER_PATH = Path(
    "data/reference_vessels/nelton_m1102_phd_2024/parameter_audit.yaml"
)


def load_ledger():
    return yaml.safe_load(LEDGER_PATH.read_text(encoding="utf-8"))


def test_m1102_thesis_ledger_is_complete_but_source_confirmation_remains_pending():
    report = audit_m1102_thesis(load_ledger())

    assert report["ledger_valid"] is True
    assert report["status"] == "close_reproduction_candidate_author_confirmation_pending"
    assert report["executable_configuration_generated"] is False
    assert report["thesis_target_vessel"] is False
    assert report["best_candidate_branch"] == "figure13_consistent|physical_drag|rate_11p6"
    assert report["hull_derivative_coverage"] == {
        "present": 16,
        "required": 16,
        "complete": True,
    }
    assert report["propeller_KT_polynomial_complete"] is True
    assert report["propeller_KQ_polynomial_complete"] is True
    assert report["resistance_sign_conflict_unresolved"] is True
    assert len(REQUIRED_HULL_DERIVATIVES) == 16


def test_m1102_ledger_requires_all_sixteen_table35_derivatives():
    ledger = load_ledger()
    del ledger["hull_derivatives_table_35"]["values"]["X_beta_beta"]

    report = audit_m1102_thesis(ledger)

    assert report["ledger_valid"] is False
    assert any("missing Table 35 hull derivatives" in error for error in report["errors"])


def test_m1102_ledger_rejects_missing_propeller_open_water_coefficients():
    ledger = load_ledger()
    ledger["propulsion_and_rudder"]["propeller"]["open_water_test"][
        "KT_coefficients_NKT_i"
    ] = [0.4, -0.3]

    report = audit_m1102_thesis(ledger)

    assert report["ledger_valid"] is False
    assert any("five CP401 KT" in error for error in report["errors"])


def test_m1102_ledger_rejects_silent_resolution_of_resistance_sign_conflict():
    ledger = load_ledger()
    ledger["resistance_sign_audit"]["conflict"]["status"] = "resolved"

    report = audit_m1102_thesis(ledger)

    assert report["ledger_valid"] is False
    assert any("R0 sign conflict" in error for error in report["errors"])


def test_m1102_ledger_preserves_separate_journal_and_thesis_parameter_versions():
    ledger = load_ledger()
    ledger["parameter_set_separation"]["thesis_table_35"]["t_P"] = 0.255

    report = audit_m1102_thesis(ledger)

    assert report["ledger_valid"] is False
    assert any("parameter version" in error for error in report["errors"])


def test_m1102_ledger_must_not_be_marked_as_the_thesis_target():
    ledger = load_ledger()
    ledger["usage_status"] = "thesis_target_vessel"

    report = audit_m1102_thesis(ledger)

    assert report["ledger_valid"] is False
    assert any("separate from the thesis target" in error for error in report["errors"])



def test_m1102_ledger_keeps_both_drift_angle_sign_interpretations():
    ledger = load_ledger()
    ledger["drift_angle_sign_audit"]["implementations_retained"] = [
        {
            "mode": "printed_eq32",
            "relation": "v_m_prime=sin(beta)",
        }
    ]

    report = audit_m1102_thesis(ledger)

    assert report["ledger_valid"] is False
    assert any(
        "both published drift-angle sign interpretations" in error
        for error in report["errors"]
    )



def test_m1102_ledger_records_simulation_rudder_rate_and_osa_definition():
    ledger = load_ledger()
    ledger["manoeuvring_prediction_rudder_rate"]["value"] = 2.32

    report = audit_m1102_thesis(ledger)

    assert report["ledger_valid"] is False
    assert any("rudder rate 11.6 deg/s" in error for error in report["errors"])
