"""Preflight target-vessel MMG parameters and their traceable provenance.

This tool checks data completeness and provenance only. It does not identify,
calibrate, or validate a vessel model and never substitutes benchmark values.
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
from typing import Any

import yaml

BASIC_REQUIRED = (
    "L_pp", "B", "d", "x_G", "D_p", "m", "I_zG", "A_R", "η",
    "m_x", "m_y", "J_z", "f_α", "ϵ", "t_R", "x_R", "a_H", "x_H",
    "γ_R_minus", "γ_R_plus", "l_R", "κ", "t_P", "w_P0", "x_P",
)
MANEUVERING_REQUIRED = (
    "k_0", "k_1", "k_2", "R_0_dash", "X_vv_dash", "X_vr_dash",
    "X_rr_dash", "X_vvvv_dash", "Y_v_dash", "Y_r_dash", "Y_vvv_dash",
    "Y_vvr_dash", "Y_vrr_dash", "Y_rrr_dash", "N_v_dash", "N_r_dash",
    "N_vvv_dash", "N_vvr_dash", "N_vrr_dash", "N_rrr_dash",
)
POSITIVE_BASIC = ("L_pp", "B", "d", "D_p", "m", "I_zG", "A_R", "η")
NONNEGATIVE_ADDED = ("m_x", "m_y", "J_z")
PROVENANCE_METHODS = {
    "measured",
    "manufacturer_spec",
    "derived",
    "identified",
    "empirical_estimate",
}
SOURCE_TYPES = {
    "technical_drawing",
    "manufacturer_spec",
    "model_test",
    "sea_trial",
    "literature",
    "system_identification",
    "other",
}
REQUIRED_VALIDATION_MANEUVERS = {"straight", "turning_circle", "zigzag"}
PROVENANCE_FIELDS = (
    [f"shipmmg_basic_params.{name}" for name in BASIC_REQUIRED]
    + [f"shipmmg_maneuvering_params.{name}" for name in MANEUVERING_REQUIRED]
    + ["shipmmg_rho_kg_m3", "shipmmg_x_R_over_Lpp"]
)


def _is_number(value: Any) -> bool:
    return (
        isinstance(value, (int, float))
        and not isinstance(value, bool)
        and math.isfinite(float(value))
    )


def _nonempty(value: Any) -> bool:
    return isinstance(value, str) and bool(value.strip())


def validate_target_vessel_config(config: Any) -> dict[str, Any]:
    """Return a machine-readable readiness report without modifying input data."""
    parameter_errors: list[str] = []
    validation_errors: list[str] = []
    warnings: list[str] = []

    if not isinstance(config, dict):
        return {
            "status": "blocked",
            "parameterization_ready": False,
            "physical_validation_ready": False,
            "errors": ["configuration root must be a YAML mapping"],
            "parameterization_errors": ["configuration root must be a YAML mapping"],
            "validation_errors": [],
            "warnings": [],
        }

    target = config.get("target_vessel")
    if not isinstance(target, dict):
        target = {}
        parameter_errors.append("target_vessel metadata mapping is required")

    for key in ("vessel_id", "vessel_class", "loading_condition"):
        if not _nonempty(target.get(key)):
            parameter_errors.append(f"target_vessel.{key} must be supplied")

    scale_basis = target.get("scale_basis")
    if not isinstance(scale_basis, str) or scale_basis not in {"full_scale", "model_scale"}:
        parameter_errors.append(
            "target_vessel.scale_basis must be 'full_scale' or 'model_scale'"
        )
    scale_ratio = target.get("scale_to_full")
    if not _is_number(scale_ratio) or not 0.0 < float(scale_ratio) <= 1.0:
        parameter_errors.append(
            "target_vessel.scale_to_full must be a finite ratio in (0, 1]; "
            "use 1.0 for full scale and a documented fraction for model scale"
        )
    elif scale_basis == "full_scale" and abs(float(scale_ratio) - 1.0) > 1e-9:
        parameter_errors.append(
            "full_scale vessel must use target_vessel.scale_to_full=1.0"
        )
    elif scale_basis == "model_scale" and abs(float(scale_ratio) - 1.0) <= 1e-9:
        parameter_errors.append(
            "model_scale vessel must declare a scale_to_full ratio below 1.0"
        )

    convention = config.get("shipmmg_coordinate_convention")
    if not isinstance(convention, str) or convention not in {"enu", "ne"}:
        parameter_errors.append(
            "shipmmg_coordinate_convention must be explicitly set to 'enu' or 'ne'"
        )
    if not _nonempty(target.get("coordinate_convention_basis")):
        parameter_errors.append(
            "target_vessel.coordinate_convention_basis must document the axis/sign verification"
        )

    basic = config.get("shipmmg_basic_params")
    if not isinstance(basic, dict):
        basic = {}
        parameter_errors.append("shipmmg_basic_params mapping is required")
    maneuvering = config.get("shipmmg_maneuvering_params")
    if not isinstance(maneuvering, dict):
        maneuvering = {}
        parameter_errors.append("shipmmg_maneuvering_params mapping is required")

    for group_name, values, required in (
        ("shipmmg_basic_params", basic, BASIC_REQUIRED),
        ("shipmmg_maneuvering_params", maneuvering, MANEUVERING_REQUIRED),
    ):
        for name in required:
            value = values.get(name)
            if value is None:
                parameter_errors.append(f"{group_name}.{name} is missing")
            elif not _is_number(value):
                parameter_errors.append(
                    f"{group_name}.{name} must be a finite numeric value (booleans are invalid)"
                )

    for name in POSITIVE_BASIC:
        value = basic.get(name)
        if _is_number(value) and float(value) <= 0.0:
            parameter_errors.append(f"shipmmg_basic_params.{name} must be positive")
    for name in NONNEGATIVE_ADDED:
        value = basic.get(name)
        if _is_number(value) and float(value) < 0.0:
            parameter_errors.append(
                f"shipmmg_basic_params.{name} must be non-negative"
            )

    rho = config.get("shipmmg_rho_kg_m3")
    if not _is_number(rho) or float(rho) <= 0.0:
        parameter_errors.append("shipmmg_rho_kg_m3 must be finite and positive")

    x_ratio = config.get("shipmmg_x_R_over_Lpp")
    if not _is_number(x_ratio):
        parameter_errors.append(
            "shipmmg_x_R_over_Lpp must be explicitly supplied as a finite number"
        )
    elif _is_number(basic.get("L_pp")) and _is_number(basic.get("x_R")):
        expected = float(x_ratio) * float(basic["L_pp"])
        actual = float(basic["x_R"])
        tolerance = max(1e-8, abs(expected) * 1e-8)
        if abs(actual - expected) > tolerance:
            parameter_errors.append(
                "shipmmg_basic_params.x_R is inconsistent with "
                "shipmmg_x_R_over_Lpp * shipmmg_basic_params.L_pp"
            )

    sources_raw = config.get("sources")
    if not isinstance(sources_raw, list):
        sources_raw = []
        parameter_errors.append("sources must be a list of traceable source records")

    source_by_id: dict[str, dict[str, Any]] = {}
    for index, source in enumerate(sources_raw):
        if not isinstance(source, dict):
            parameter_errors.append(f"sources[{index}] must be a mapping")
            continue
        source_id = source.get("id")
        if not _nonempty(source_id):
            parameter_errors.append(f"sources[{index}].id must be a non-empty string")
            continue
        if source_id in source_by_id:
            parameter_errors.append(f"duplicate source id: {source_id}")
            continue
        if not _nonempty(source.get("title")):
            parameter_errors.append(f"sources[{index}].title is required")
        source_type = source.get("source_type")
        if not isinstance(source_type, str) or source_type not in SOURCE_TYPES:
            parameter_errors.append(
                f"sources[{index}].source_type must be one of {sorted(SOURCE_TYPES)}"
            )
        if not _nonempty(source.get("reference")):
            parameter_errors.append(
                f"sources[{index}].reference must be a URL or repository-relative file path"
            )
        source_by_id[source_id] = source

    provenance = config.get("parameter_provenance")
    if not isinstance(provenance, dict):
        provenance = {}
        parameter_errors.append("parameter_provenance mapping is required")

    empirical_estimate_count = 0
    for field in PROVENANCE_FIELDS:
        entry = provenance.get(field)
        if not isinstance(entry, dict):
            parameter_errors.append(f"parameter_provenance.{field} is missing")
            continue
        source_id = entry.get("source_id")
        if not _nonempty(source_id) or source_id not in source_by_id:
            parameter_errors.append(
                f"parameter_provenance.{field}.source_id must reference an existing source"
            )
        if not _nonempty(entry.get("locator")):
            parameter_errors.append(
                f"parameter_provenance.{field}.locator must identify a page, table, figure, "
                "equation or dataset field"
            )
        method = entry.get("method")
        if not isinstance(method, str) or method not in PROVENANCE_METHODS:
            parameter_errors.append(
                f"parameter_provenance.{field}.method must be one of {sorted(PROVENANCE_METHODS)}"
            )
        uncertainty = entry.get("uncertainty")
        if not (
            _is_number(uncertainty)
            and float(uncertainty) >= 0.0
            or _nonempty(uncertainty)
        ):
            parameter_errors.append(
                f"parameter_provenance.{field}.uncertainty must be a non-negative number "
                "or an explicit note such as 'not_reported'"
            )
        if method == "derived" and not _nonempty(entry.get("derivation")):
            parameter_errors.append(
                f"parameter_provenance.{field}.derivation is required for derived values"
            )
        if method == "identified":
            if not _nonempty(entry.get("dataset_id")):
                parameter_errors.append(
                    f"parameter_provenance.{field}.dataset_id is required for identified values"
                )
            if not _nonempty(entry.get("identification_method")):
                parameter_errors.append(
                    f"parameter_provenance.{field}.identification_method is required "
                    "for identified values"
                )
        if method == "empirical_estimate":
            empirical_estimate_count += 1

    if empirical_estimate_count:
        warnings.append(
            f"{empirical_estimate_count} MMG parameters are empirical estimates; "
            "they are initial priors, not identified or physically validated coefficients"
        )

    paired_compatible: bool | None = None
    if _is_number(x_ratio):
        paired_compatible = abs(float(x_ratio) + 0.5) <= 1e-9
        if not paired_compatible:
            warnings.append(
                "The current pymaneuvering-to-ShipMMG paired adapter only supports "
                "x_R/Lpp=-0.5. A different target rudder arm requires an upstream "
                "pymaneuvering yaw-moment modification or a ShipMMG-only target model."
            )

    model_status = target.get("model_status", "unparameterized")
    valid_model_statuses = {
        "unparameterized",
        "parameterized",
        "calibrated",
        "validated",
    }
    if not isinstance(model_status, str) or model_status not in valid_model_statuses:
        parameter_errors.append(
            "target_vessel.model_status must be one of "
            "unparameterized, parameterized, calibrated or validated"
        )

    validation_trials = target.get("validation_trials", [])
    if not isinstance(validation_trials, list):
        validation_trials = []
        validation_errors.append("target_vessel.validation_trials must be a list")

    validated_maneuvers: set[str] = set()
    for index, trial in enumerate(validation_trials):
        if not isinstance(trial, dict):
            validation_errors.append(
                f"target_vessel.validation_trials[{index}] must be a mapping"
            )
            continue
        maneuver = trial.get("maneuver")
        source_id = trial.get("source_id")
        trial_is_declared = True
        if not isinstance(maneuver, str) or maneuver not in REQUIRED_VALIDATION_MANEUVERS:
            validation_errors.append(
                f"target_vessel.validation_trials[{index}].maneuver must be one of "
                f"{sorted(REQUIRED_VALIDATION_MANEUVERS)}"
            )
            trial_is_declared = False
        source = source_by_id.get(source_id) if _nonempty(source_id) else None
        if (
            source is None
            or not isinstance(source.get("source_type"), str)
            or source.get("source_type") not in {"model_test", "sea_trial"}
        ):
            validation_errors.append(
                f"target_vessel.validation_trials[{index}] must reference a "
                "model_test or sea_trial source"
            )
            trial_is_declared = False
        if not _nonempty(trial.get("test_condition")):
            validation_errors.append(
                f"target_vessel.validation_trials[{index}].test_condition is required"
            )
            trial_is_declared = False
        if not _nonempty(trial.get("data_reference")):
            validation_errors.append(
                f"target_vessel.validation_trials[{index}].data_reference is required"
            )
            trial_is_declared = False
        if trial_is_declared and maneuver in REQUIRED_VALIDATION_MANEUVERS:
            validated_maneuvers.add(maneuver)

    if model_status == "validated":
        missing_maneuvers = REQUIRED_VALIDATION_MANEUVERS - validated_maneuvers
        if missing_maneuvers:
            validation_errors.append(
                "validated model_status requires source-backed straight, turning_circle and "
                f"zigzag trials; missing {sorted(missing_maneuvers)}"
            )
        if empirical_estimate_count:
            validation_errors.append(
                "model_status cannot be 'validated' while empirical_estimate parameters remain"
            )

    parameterization_ready = not parameter_errors
    validation_evidence_declared = (
        parameterization_ready
        and model_status == "validated"
        and not validation_errors
        and REQUIRED_VALIDATION_MANEUVERS.issubset(validated_maneuvers)
    )
    # This preflight only reads declarations. It does not open the referenced trial
    # files, compare measured and simulated trajectories, or perform scientific review.
    # Therefore it must never certify physical validation.
    physical_validation_ready = False
    if validation_evidence_declared:
        status = "validation_evidence_declared_review_required"
        warnings.append(
            "The configuration declares straight, turning-circle and zig-zag trial evidence, "
            "but this preflight does not inspect the referenced files or compare model outputs. "
            "Independent technical review is required; physical validation is not certified."
        )
    elif parameterization_ready:
        status = "parameterized_not_physically_validated"
    else:
        status = "blocked"

    return {
        "status": status,
        "parameterization_ready": parameterization_ready,
        "validation_evidence_declared": validation_evidence_declared,
        "physical_validation_ready": physical_validation_ready,
        "physical_validation_review_required": validation_evidence_declared,
        "target_vessel_id": target.get("vessel_id"),
        "model_status": model_status,
        "shipmmg_parameter_count": len(BASIC_REQUIRED) + len(MANEUVERING_REQUIRED),
        "parameter_provenance_required_count": len(PROVENANCE_FIELDS),
        "source_count": len(source_by_id),
        "empirical_estimate_count": empirical_estimate_count,
        "pymaneuvering_shipmmg_pairing_compatible": paired_compatible,
        "validated_maneuvers": sorted(validated_maneuvers),
        "parameterization_errors": parameter_errors,
        "validation_errors": validation_errors,
        "errors": parameter_errors + validation_errors,
        "warnings": warnings,
        "scope_note": (
            "This is a parameter/provenance preflight only. It does not identify coefficients, "
            "run MMG, calibrate a model, or establish physical validity."
        ),
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--config",
        type=Path,
        default=Path("configs/ship_parameters.yaml"),
        help="Target-vessel parameter YAML",
    )
    parser.add_argument(
        "--json-out",
        type=Path,
        help="Optional path for the machine-readable readiness report",
    )
    parser.add_argument(
        "--require-physical-validation",
        action="store_true",
        help="Return failure unless source-backed physical validation is complete",
    )
    args = parser.parse_args()

    if not args.config.is_file():
        parser.error(f"configuration file does not exist: {args.config}")
    try:
        config = yaml.safe_load(args.config.read_text(encoding="utf-8"))
    except (OSError, yaml.YAMLError) as exc:
        parser.error(f"cannot read YAML configuration: {exc}")

    report = validate_target_vessel_config(config)
    rendered = json.dumps(report, ensure_ascii=False, indent=2)
    print(rendered)
    if args.json_out is not None:
        args.json_out.parent.mkdir(parents=True, exist_ok=True)
        args.json_out.write_text(rendered + "\n", encoding="utf-8")

    if args.require_physical_validation:
        return 0 if report["physical_validation_ready"] else 2
    return 0 if report["parameterization_ready"] else 2


if __name__ == "__main__":
    raise SystemExit(main())
