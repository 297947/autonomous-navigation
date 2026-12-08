"""Audit whether the published Nawigator XXI N7 ledger can support a faithful ShipMMG reproduction.

This is a fail-closed readiness report. It never creates or executes vessel parameters.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
from typing import Any

import yaml

REQUIRED_HULL_DERIVATIVES = (
    "X_vv",
    "X_vr",
    "X_rr",
    "X_vvvv",
    "Y_v",
    "Y_r",
    "Y_vvv",
    "Y_vvr",
    "Y_vrr",
    "Y_rrr",
    "N_v",
    "N_r",
    "N_vvv",
    "N_vvr",
    "N_vrr",
    "N_rrr",
)

SHIPMMG_BASIC_FIELDS = (
    "L_pp",
    "B",
    "d",
    "x_G",
    "D_p",
    "m",
    "I_zG",
    "A_R",
    "η",
    "m_x",
    "m_y",
    "J_z",
    "f_α",
    "ϵ",
    "t_R",
    "x_R",
    "a_H",
    "x_H",
    "γ_R_minus",
    "γ_R_plus",
    "l_R",
    "κ",
    "t_P",
    "w_P0",
    "x_P",
)

SHIPMMG_MANEUVERING_FIELDS = (
    "k_0",
    "k_1",
    "k_2",
    "R_0_dash",
    "X_vv_dash",
    "X_vr_dash",
    "X_rr_dash",
    "X_vvvv_dash",
    "Y_v_dash",
    "Y_r_dash",
    "Y_vvv_dash",
    "Y_vvr_dash",
    "Y_vrr_dash",
    "Y_rrr_dash",
    "N_v_dash",
    "N_r_dash",
    "N_vvv_dash",
    "N_vvr_dash",
    "N_vrr_dash",
    "N_rrr_dash",
)

BASIC_FIELD_STATUS = {
    "L_pp": "source_conflict",
    "B": "sourced",
    "d": "source_variation",
    "x_G": "sourced",
    "D_p": "sourced",
    "m": "derived_requires_water_density",
    "I_zG": "derived_requires_water_density",
    "A_R": "sourced",
    "η": "sourced",
    "m_x": "derived_from_added_mass_ratio",
    "m_y": "derived_from_added_mass_ratio",
    "J_z": "derived_from_added_inertia_ratio",
    "f_α": "sourced",
    "ϵ": "sourced",
    "t_R": "sourced",
    "x_R": "derived_from_x_R_prime_and_Lpp",
    "a_H": "sourced",
    "x_H": "derived_from_x_H_prime_and_Lpp",
    "γ_R_minus": "sourced",
    "γ_R_plus": "sourced",
    "l_R": "sourced",
    "κ": "sourced",
    "t_P": "sourced",
    "w_P0": "sourced",
    "x_P": "derived_from_aft_perpendicular_position_and_Lpp",
}


def audit_nawigator_n7(ledger: Any) -> dict[str, Any]:
    """Return source and backend readiness without resolving or inventing parameters."""
    errors: list[str] = []
    blockers: list[str] = []
    warnings: list[str] = []

    if not isinstance(ledger, dict):
        return {
            "status": "invalid_ledger",
            "ledger_valid": False,
            "executable_configuration_generated": False,
            "errors": ["ledger root must be a YAML mapping"],
            "blockers": [],
            "warnings": [],
        }

    if ledger.get("reference_vessel_id") != "nawigator_xxi_n7":
        errors.append("reference_vessel_id must be 'nawigator_xxi_n7'")
    if ledger.get("executable_shipmmg_configuration") is not False:
        errors.append("N7 literature ledger must remain non-executable")
    if ledger.get("usage_status") != "literature_reference_only_not_thesis_target":
        errors.append("N7 must remain a literature reference, not the thesis target")

    hull = ledger.get("n7_hull_derivatives")
    hull_values = hull.get("values") if isinstance(hull, dict) else None
    if not isinstance(hull_values, dict):
        hull_values = {}
        errors.append("n7_hull_derivatives.values mapping is required")
    missing_hull = sorted(set(REQUIRED_HULL_DERIVATIVES) - set(hull_values))
    extra_hull = sorted(set(hull_values) - set(REQUIRED_HULL_DERIVATIVES))
    if missing_hull:
        errors.append(f"missing N7 hull derivatives: {missing_hull}")
    if extra_hull:
        warnings.append(f"unmapped N7 hull derivative keys: {extra_hull}")

    lpp = ledger.get("principal_particulars", {}).get("Lpp_m", {})
    if lpp.get("status") != "unresolved_conflict":
        errors.append("Lpp_m must retain its unresolved source conflict")
    else:
        values = {
            item.get("value")
            for item in lpp.get("values", [])
            if isinstance(item, dict)
        }
        if values != {54.13, 56.85}:
            errors.append("Lpp_m must preserve both 54.13 m and 56.85 m source values")

    pitch = ledger.get("propulsion_and_rudder", {}).get("propeller_pitch_ratio", {})
    if pitch.get("status") != "unresolved_conflict":
        errors.append("propeller pitch ratio must retain its unresolved source conflict")
    else:
        values = {
            item.get("value")
            for item in pitch.get("values", [])
            if isinstance(item, dict)
        }
        if values != {0.924, 0.942}:
            errors.append("P/D must preserve both 0.924 and 0.942 source values")

    blockers.extend(ledger.get("blocking_items", []))
    blockers.extend(
        [
            "N7 Table 4 gives R0=-0.0138 while the paper's hull-force equation uses -R0; "
            "the sign must be clarified before mapping to ShipMMG's positive "
            "resistance convention.",
            "The N7 wake-fraction law uses C1/C2 parameters; stock ShipMMG uses a different "
            "Gaussian wake-fraction expression, so an unmodified ShipMMG run is "
            "not an exact N7 reproduction.",
            "The N7 vessel has a controllable-pitch propeller, but the current ShipMMG adapter "
            "does not expose a dynamic CPP pitch input.",
            "The paper identifies a Becker rudder but presents a generic conventional-rudder "
            "force equation; adequacy of the stock ShipMMG rudder model requires review.",
            "The N7 full-scale trials are deep-water Baltic trials; they do not validate inland "
            "shallow-water or bank-effect behaviour.",
        ]
    )

    interactions = ledger.get("n7_rudder_propeller_interaction", {})
    interaction_values = interactions.get("values", {}) if isinstance(interactions, dict) else {}
    if "R_0_dash" not in interaction_values and "R0" not in interaction_values:
        errors.append("N7 Table 4 resistance coefficient is missing from the ledger")
    unresolved = interactions.get("unresolved", []) if isinstance(interactions, dict) else []
    if not any("C_2_beta_P_negative" in str(item) for item in unresolved):
        errors.append("the missing negative-branch C2 wake parameter must remain explicit")

    raw_data = ledger.get("full_scale_validation", {}).get("raw_time_history", {})
    raw_download = raw_data.get("available_as_public_download")
    if raw_download is not False:
        errors.append("raw manoeuvring time-history availability must remain explicitly false")

    if len(hull_values) == len(REQUIRED_HULL_DERIVATIVES) and not missing_hull:
        hull_coverage = len(REQUIRED_HULL_DERIVATIVES)
    else:
        hull_coverage = len(set(hull_values) & set(REQUIRED_HULL_DERIVATIVES))

    ledger_valid = not errors
    return {
        "status": "blocked_exact_reproduction" if ledger_valid else "invalid_ledger",
        "ledger_valid": ledger_valid,
        "executable_configuration_generated": False,
        "reference_vessel_id": ledger.get("reference_vessel_id"),
        "reference_role": "full_scale_deep_water_literature_MMG_reference_only",
        "thesis_target_vessel": False,
        "n7_hull_derivative_coverage": {
            "present": hull_coverage,
            "required": len(REQUIRED_HULL_DERIVATIVES),
            "complete": hull_coverage == len(REQUIRED_HULL_DERIVATIVES),
        },
        "shipmmg_basic_field_mapping": {
            "field_count": len(SHIPMMG_BASIC_FIELDS),
            "status_by_field": BASIC_FIELD_STATUS,
        },
        "shipmmg_maneuvering_field_count": len(SHIPMMG_MANEUVERING_FIELDS),
        "published_full_scale_turning_conditions": 3,
        "published_modified_zigzag_experimental_comparison": True,
        "complete_public_raw_time_history": False,
        "exact_stock_shipmmg_reproduction_ready": False,
        "blockers": blockers,
        "errors": errors,
        "warnings": warnings,
        "scope_note": (
            "This is a literature-to-backend completeness audit only. It does not construct "
            "parameters, execute MMG, identify coefficients, or certify physical validation."
        ),
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--ledger",
        type=Path,
        default=Path("data/reference_vessels/nawigator_xxi_n7/parameter_audit.yaml"),
    )
    parser.add_argument("--json-out", type=Path)
    parser.add_argument(
        "--require-executable",
        action="store_true",
        help="Return failure unless an exact executable N7 reproduction is ready",
    )
    args = parser.parse_args()

    if not args.ledger.is_file():
        parser.error(f"ledger does not exist: {args.ledger}")
    try:
        ledger = yaml.safe_load(args.ledger.read_text(encoding="utf-8"))
    except (OSError, yaml.YAMLError) as exc:
        parser.error(f"cannot read N7 ledger: {exc}")

    report = audit_nawigator_n7(ledger)
    rendered = json.dumps(report, ensure_ascii=False, indent=2)
    print(rendered)
    if args.json_out is not None:
        args.json_out.parent.mkdir(parents=True, exist_ok=True)
        args.json_out.write_text(rendered + "\n", encoding="utf-8")

    if args.require_executable:
        return 2
    return 0 if report["ledger_valid"] else 2


if __name__ == "__main__":
    raise SystemExit(main())
