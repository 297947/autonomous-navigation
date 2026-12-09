"""Fail-closed readiness audit for the public Nelton 2024 cargo-ship MMG reference.

This audit validates literature-source coverage only. It never creates an executable
parameter file, estimates missing values, or runs a manoeuvring simulation.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
from typing import Any

import yaml

REQUIRED_HULL_DERIVATIVES = (
    "X_beta_beta",
    "X_beta_r",
    "X_r_r",
    "X_beta_beta_beta_beta",
    "Y_beta",
    "Y_r",
    "Y_beta_beta_beta",
    "Y_beta_beta_r",
    "Y_beta_r_r",
    "Y_r_r_r",
    "N_beta",
    "N_r",
    "N_beta_beta_beta",
    "N_beta_beta_r",
    "N_r_r",
    "N_r_r_r",
)

REQUIRED_BLOCKER_FRAGMENTS = (
    "open-water KT(J)",
    "model displacement mass",
    "xP_prime",
    "lR_prime",
    "k_x",
    "real or model scale",
    "beta and r_prime",
    "free-running",
)


def audit_nelton_2024(ledger: Any) -> dict[str, Any]:
    """Return source coverage and exact-reproduction readiness without filling gaps."""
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

    if ledger.get("reference_vessel_id") != "nelton_2024_container_cargo":
        errors.append("reference_vessel_id must be 'nelton_2024_container_cargo'")
    if ledger.get("executable_shipmmg_configuration") is not False:
        errors.append("Nelton literature ledger must remain non-executable")
    if ledger.get("usage_status") != "literature_reference_only_not_thesis_target":
        errors.append("Nelton must remain a literature reference, not the thesis target")

    hull = ledger.get("hull_derivatives")
    hull_values = hull.get("values") if isinstance(hull, dict) else None
    if not isinstance(hull_values, dict):
        hull_values = {}
        errors.append("hull_derivatives.values mapping is required")

    missing_hull = sorted(set(REQUIRED_HULL_DERIVATIVES) - set(hull_values))
    extra_hull = sorted(set(hull_values) - set(REQUIRED_HULL_DERIVATIVES))
    if missing_hull:
        errors.append(f"missing published hull derivatives: {missing_hull}")
    if extra_hull:
        warnings.append(f"unmapped hull derivative keys: {extra_hull}")

    propulsion = ledger.get("propulsion_and_rudder", {})
    propeller = propulsion.get("propeller", {}) if isinstance(propulsion, dict) else {}
    kt = propeller.get("open_water_KT_polynomial", {})
    if kt.get("status") != "not_reported":
        errors.append("open-water KT(J) coefficients must remain explicitly not_reported")

    x_p = propeller.get("longitudinal_position_xP_prime", {})
    if x_p.get("status") != "not_reported":
        errors.append("xP_prime must remain explicitly not_reported")

    mass = ledger.get("principal_particulars", {}).get("displacement_mass_kg", {})
    if mass.get("status") != "not_reported":
        errors.append("model displacement mass must remain explicitly not_reported")

    model_interactions = propulsion.get("rudder", {}).get("interaction_sets", {}).get(
        "model_test", {}
    )
    l_r = model_interactions.get("l_R_prime", {})
    if l_r.get("status") != "not_reported" or l_r.get("source_value") is not None:
        errors.append(
            "model-test l_R_prime must remain not_reported; do not copy the numerical value"
        )

    test_conditions = ledger.get("published_test_conditions", {}).get(
        "manoeuvring_prediction", {}
    )
    scale_status = test_conditions.get("scale_consistency", {}).get("status")
    if scale_status != "unresolved":
        errors.append("rudder/propeller manoeuvring scale ambiguity must remain unresolved")

    results = ledger.get("published_manoeuvring_indices", {})
    if results.get("not_free_running_measurements") is not True:
        errors.append(\n            "Table 5 must be identified as simulated predictions, not free-running trials"\n        )
    if not str(results.get("data_type", "")).startswith("simulated_predictions"):
        errors.append("published manoeuvring data type must remain simulation predictions")

    blockers.extend(ledger.get("blocking_items", []))
    missing_blocker_groups = [
        fragment
        for fragment in REQUIRED_BLOCKER_FRAGMENTS
        if not any(fragment.lower() in str(item).lower() for item in blockers)
    ]
    if missing_blocker_groups:
        errors.append(
            "required exact-reproduction blockers are missing from ledger: "
            f"{missing_blocker_groups}"
        )

    ledger_valid = not errors
    hull_coverage = len(set(hull_values) & set(REQUIRED_HULL_DERIVATIVES))

    return {
        "status": "blocked_exact_reproduction" if ledger_valid else "invalid_ledger",
        "ledger_valid": ledger_valid,
        "executable_configuration_generated": False,
        "reference_vessel_id": ledger.get("reference_vessel_id"),
        "reference_role": "public_standard_mmg_cargo_ship_method_reference_only",
        "thesis_target_vessel": False,
        "hull_derivative_coverage": {
            "present": hull_coverage,
            "required": len(REQUIRED_HULL_DERIVATIVES),
            "complete": hull_coverage == len(REQUIRED_HULL_DERIVATIVES),
            "basis": "beta_and_r_prime",
        },
        "publicly_reported_interaction_sets": ["model_test", "numerical", "regression"],
        "model_test_l_R_prime_reported": False,
        "propeller_open_water_KT_polynomial_complete": False,
        "model_displacement_mass_reported": False,
        "propeller_longitudinal_position_reported": False,
        "manoeuvring_scale_consistency_resolved": False,
        "table_5_is_independent_free_running_validation": False,
        "exact_stock_shipmmg_reproduction_ready": False,
        "blockers": blockers,
        "errors": errors,
        "warnings": warnings,
        "scope_note": (
            "This is a literature-to-model completeness audit only. It does not construct "
            "parameters, estimate missing values, execute MMG, identify coefficients, or "
            "certify physical validation."
        ),
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--ledger",
        type=Path,
        default=Path("data/reference_vessels/nelton_2024/parameter_audit.yaml"),
    )
    parser.add_argument("--json-out", type=Path)
    parser.add_argument(
        "--require-executable",
        action="store_true",
        help="Return failure unless an exact executable reproduction is ready",
    )
    args = parser.parse_args()

    if not args.ledger.is_file():
        parser.error(f"ledger does not exist: {args.ledger}")
    try:
        ledger = yaml.safe_load(args.ledger.read_text(encoding="utf-8"))
    except (OSError, yaml.YAMLError) as exc:
        parser.error(f"cannot read Nelton 2024 ledger: {exc}")

    report = audit_nelton_2024(ledger)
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
