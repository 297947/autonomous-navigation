"""Fail-closed source audit for the public Nelton M1102 PhD-thesis dataset."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
from typing import Any

import yaml

REQUIRED_HULL_DERIVATIVES = (
    "X_beta_beta",
    "X_beta_beta_beta_beta",
    "X_beta_r",
    "X_r_r",
    "Y_beta",
    "Y_beta_beta_beta",
    "Y_beta_beta_r",
    "Y_beta_r_r",
    "Y_r",
    "Y_r_r_r",
    "N_beta",
    "N_beta_beta_beta",
    "N_beta_beta_r",
    "N_beta_r_r",
    "N_r",
    "N_r_r_r",
)


def audit_m1102_thesis(ledger: Any) -> dict[str, Any]:
    errors: list[str] = []
    warnings: list[str] = []

    if not isinstance(ledger, dict):
        return {
            "status": "invalid_ledger",
            "ledger_valid": False,
            "executable_configuration_generated": False,
            "errors": ["ledger root must be a YAML mapping"],
            "warnings": [],
        }

    if ledger.get("reference_vessel_id") != "nelton_m1102_phd_2024":
        errors.append("unexpected reference_vessel_id")
    if ledger.get("executable_shipmmg_configuration") is not False:
        errors.append("literature ledger must remain non-executable")
    if ledger.get("usage_status") != "independent_literature_benchmark_not_thesis_target":
        errors.append("M1102 must remain separate from the thesis target vessel")

    derivatives = ledger.get("hull_derivatives_table_35", {}).get("values", {})
    missing_derivatives = sorted(set(REQUIRED_HULL_DERIVATIVES) - set(derivatives))
    if missing_derivatives:
        errors.append(f"missing Table 35 hull derivatives: {missing_derivatives}")

    propeller = ledger.get("propulsion_and_rudder", {}).get("propeller", {})
    open_water = propeller.get("open_water_test", {})
    if len(open_water.get("KT_coefficients_NKT_i", [])) != 5:
        errors.append("five CP401 KT polynomial coefficients are required")
    if len(open_water.get("KQ_coefficients_NKQ_i", [])) != 5:
        errors.append("five CP401 KQ polynomial coefficients are required")

    if propeller.get("longitudinal_position_x_P_prime", {}).get("value") != -0.491:
        errors.append("M1102 xP/Lpp must remain the sourced Table 1 value -0.491")
    if propeller.get("thrust_deduction_t_P", {}).get("value") != 0.211:
        errors.append("Table 35 thesis tP=0.211 must not be replaced by the journal value")
    if propeller.get("nominal_wake_fraction_w_P0", {}).get("value") != 0.279:
        errors.append("Table 35 thesis wP0=0.279 must not be replaced by the journal value")

    mass = ledger.get("derived_nondimensional_rigid_body", {})
    if mass.get("m_prime", {}).get("status") != "derived":
        errors.append("nondimensional rigid-body mass must be labelled derived")
    if mass.get("I_zG_prime", {}).get("status") != "derived":
        errors.append("nondimensional yaw inertia must be labelled derived")

    drift_audit = ledger.get("drift_angle_sign_audit", {})
    if drift_audit.get("status") != "unresolved_internal_source_ambiguity":
        errors.append("drift-angle sign ambiguity must remain explicit")
    drift_modes = {
        item.get("mode")
        for item in drift_audit.get("implementations_retained", [])
        if isinstance(item, dict)
    }
    if drift_modes != {"printed_eq32", "figure13_consistent"}:
        errors.append("both published drift-angle sign interpretations must be retained")

    sign_audit = ledger.get("resistance_sign_audit", {})
    if sign_audit.get("conflict", {}).get("status") != "unresolved_sign_convention":
        errors.append("R0 sign conflict must remain explicit until branch comparison")
    if sign_audit.get("R_0_prime_table_35", {}).get("value") != -0.0149:
        errors.append("signed Table 35 R0' value must be preserved")

    validation = ledger.get("free_running_validation_table_36", {})
    if validation.get("status") != (
        "published_model_free_running_experiment_vs_numerical_prediction"
    ):
        errors.append("Table 36 must be identified as free-running model experiment vs simulation")
    if not validation.get("starboard_turning_circle_35_deg"):
        errors.append("35-degree free-running turning validation data are required")
    if not validation.get("zigzag_10_10_first_starboard"):
        errors.append("10/10 zig-zag validation data are required")
    if not validation.get("zigzag_20_20_first_starboard"):
        errors.append("20/20 zig-zag validation data are required")

    prediction_rate = ledger.get("manoeuvring_prediction_rudder_rate", {})
    if prediction_rate.get("value") != 11.6:
        errors.append("Section 6.3 manoeuvring prediction rudder rate 11.6 deg/s must be retained")
    if prediction_rate.get("status") != "reported_in_section_6_3_scale_ambiguous":
        errors.append("manoeuvring prediction rudder-rate scale ambiguity must remain explicit")

    osa_definition = ledger.get("table_36_osa_definition", {})
    if osa_definition.get("status") != "standard_overshoot_beyond_commanded_heading":
        errors.append("Table 36 OSA must be recorded as overshoot beyond the commanded heading")

    separation = ledger.get("parameter_set_separation", {})
    if separation.get("thesis_table_35", {}).get("t_P") != 0.211:
        errors.append("thesis Table 35 parameter version must be kept separate")
    if separation.get("earlier_2024_journal_article", {}).get("t_P") != 0.255:
        errors.append("earlier journal parameter version must be recorded separately")

    blockers = ledger.get("blocking_items", [])
    if not any("R0" in str(item) and "sign" in str(item).lower() for item in blockers):
        errors.append("explicit R0 sign blocker is required")
    if not any("raw" in str(item).lower() and "time" in str(item).lower() for item in blockers):
        warnings.append("raw free-running time-history limitation is not listed")

    ledger_valid = not errors
    return {
        "status": (
            "close_reproduction_candidate_author_confirmation_pending"
            if ledger_valid
            else "invalid_ledger"
        ),
        "ledger_valid": ledger_valid,
        "executable_configuration_generated": False,
        "reference_vessel_id": ledger.get("reference_vessel_id"),
        "thesis_target_vessel": False,
        "best_candidate_branch": (
            "figure13_consistent|physical_drag|rate_11p6"
            if ledger_valid
            else None
        ),
        "table36_branch_audit_available": ledger_valid,
        "hull_derivative_coverage": {
            "present": len(set(derivatives) & set(REQUIRED_HULL_DERIVATIVES)),
            "required": len(REQUIRED_HULL_DERIVATIVES),
            "complete": not missing_derivatives,
        },
        "propeller_KT_polynomial_complete": len(open_water.get("KT_coefficients_NKT_i", [])) == 5,
        "propeller_KQ_polynomial_complete": len(open_water.get("KQ_coefficients_NKQ_i", [])) == 5,
        "nondimensional_rigid_body_mass_derived": (
            mass.get("m_prime", {}).get("status") == "derived"
        ),
        "nondimensional_yaw_inertia_derived": mass.get("I_zG_prime", {}).get("status") == "derived",
        "resistance_sign_conflict_unresolved": (
            sign_audit.get("conflict", {}).get("status") == "unresolved_sign_convention"
        ),
        "drift_angle_sign_conflict_unresolved": (
            drift_audit.get("status") == "unresolved_internal_source_ambiguity"
        ),
        "manoeuvring_prediction_rudder_rate_deg_s": prediction_rate.get("value"),
        "table36_osa_definition_recorded": (
            osa_definition.get("status") == "standard_overshoot_beyond_commanded_heading"
        ),
        "free_running_validation_summary_present": bool(validation),
        "blockers": blockers,
        "errors": errors,
        "warnings": warnings,
        "scope_note": (
            "The public parameter ledger and Table 36 branch comparison support a close "
            "independent reproduction candidate under explicit interpretations. The "
            "source sign/scale ambiguities still need author confirmation; this audit "
            "does not certify the original Simulink implementation, target-vessel validity "
            "or operational safety."
        ),
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--ledger",
        type=Path,
        default=Path(
            "data/reference_vessels/nelton_m1102_phd_2024/parameter_audit.yaml"
        ),
    )
    parser.add_argument("--json-out", type=Path)
    parser.add_argument(
        "--require-reproduction-ready",
        action="store_true",
        help="Return failure while the source R0 sign branch remains unresolved",
    )
    args = parser.parse_args()

    if not args.ledger.is_file():
        parser.error(f"ledger does not exist: {args.ledger}")
    try:
        ledger = yaml.safe_load(args.ledger.read_text(encoding="utf-8"))
    except (OSError, yaml.YAMLError) as exc:
        parser.error(f"cannot read M1102 thesis ledger: {exc}")

    report = audit_m1102_thesis(ledger)
    rendered = json.dumps(report, ensure_ascii=False, indent=2)
    print(rendered)
    if args.json_out is not None:
        args.json_out.parent.mkdir(parents=True, exist_ok=True)
        args.json_out.write_text(rendered + "\n", encoding="utf-8")

    if args.require_reproduction_ready:
        return 2
    return 0 if report["ledger_valid"] else 2


if __name__ == "__main__":
    raise SystemExit(main())
