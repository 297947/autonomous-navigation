"""Derive a transparent geometry envelope for a 1,000 t displacement cargo design.

This is a design-screening tool, not an identified-vessel parameter generator.
It deliberately derives block coefficient from displacement mass and candidate
particulars; it never converts DWT into displacement.
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
from typing import Any

import yaml

DEFAULT_BASIS = Path(
    "data/reference_vessels/target_cargo_1000t_design_basis/design_envelope.yaml"
)


def _finite_positive(value: Any, label: str) -> float:
    if (
        isinstance(value, bool)
        or not isinstance(value, (int, float))
        or not math.isfinite(float(value))
        or float(value) <= 0.0
    ):
        raise ValueError(f"{label} must be a finite positive number")
    return float(value)


def _lpp_from_scenario(scenario: dict[str, Any]) -> tuple[float, str]:
    dimensions = scenario.get("reported_dimensions", {})
    if "lpp_m" in dimensions:
        value = _finite_positive(
            dimensions["lpp_m"], "reported_dimensions.lpp_m"
        )
        return value, "reported"
    length = _finite_positive(
        dimensions.get("length_m"), "reported_dimensions.length_m"
    )
    assumptions = scenario.get("assumptions", {})
    ratio = _finite_positive(
        assumptions.get("lpp_to_reported_length_ratio"),
        "assumptions.lpp_to_reported_length_ratio",
    )
    if not 0.90 <= ratio <= 0.97:
        raise ValueError(
            f"{scenario.get('id')}: Lpp/length ratio {ratio} is outside "
            "the declared 0.90-0.97 range"
        )
    return length * ratio, "derived_from_reported_length_and_assumed_ratio"


def _cb_for_dimensions(
    displacement_volume_m3: float,
    lpp_m: float,
    breadth_m: float,
    draft_m: float,
) -> float:
    return displacement_volume_m3 / (lpp_m * breadth_m * draft_m)


def evaluate_scenario(
    scenario: dict[str, Any],
    displacement_volume_m3: float,
    cb_min: float,
    cb_max: float,
    working_id: str,
    displacement_mass_kg: float,
) -> dict[str, Any]:
    dimensions = scenario.get("reported_dimensions", {})
    assumptions = scenario.get("assumptions", {})
    lpp_m, lpp_method = _lpp_from_scenario(scenario)
    breadth_m = _finite_positive(
        dimensions.get("breadth_m"), "reported_dimensions.breadth_m"
    )
    draft_m = _finite_positive(dimensions.get("draft_m"), "reported_dimensions.draft_m")
    cb = _cb_for_dimensions(displacement_volume_m3, lpp_m, breadth_m, draft_m)
    source_dwt_t = dimensions.get("dwt_t")
    if source_dwt_t is None:
        dwt_compatibility = {
            "status": "not_assessable_source_DWT_not_reported",
            "reported_DWT_t": None,
            "minimum_displacement_mass_kg_from_DWT": None,
            "target_displacement_mass_exceeds_DWT": None,
            "same_source_vessel_can_have_target_displacement": None,
        }
    else:
        source_dwt_kg = (
            _finite_positive(source_dwt_t, "reported_dimensions.dwt_t") * 1000.0
        )
        target_mass_exceeds_dwt = displacement_mass_kg > source_dwt_kg
        dwt_compatibility = {
            "status": (
                "DWT_below_target_displacement_possible_but_unconfirmed"
                if target_mass_exceeds_dwt
                else "source_vessel_physically_incompatible_with_target_displacement"
            ),
            "reported_DWT_t": float(source_dwt_t),
            "minimum_displacement_mass_kg_from_DWT": source_dwt_kg,
            "target_displacement_mass_exceeds_DWT": target_mass_exceeds_dwt,
            "same_source_vessel_can_have_target_displacement": target_mass_exceeds_dwt,
            "reason": (
                "Displacement must exceed DWT because lightship mass is positive."
            ),
        }

    ratio_sensitivity = assumptions.get("ratio_sensitivity", [])
    cb_sensitivity = []
    if "lpp_m" not in dimensions and ratio_sensitivity:
        length = _finite_positive(
            dimensions.get("length_m"), "reported_dimensions.length_m"
        )
        for ratio in ratio_sensitivity:
            ratio = _finite_positive(ratio, "ratio_sensitivity item")
            if not 0.90 <= ratio <= 0.97:
                raise ValueError(
                    f"{scenario.get('id')}: sensitivity ratio outside 0.90-0.97"
                )
            candidate_lpp = length * ratio
            cb_sensitivity.append(
                {
                    "lpp_to_length_ratio": ratio,
                    "lpp_m": candidate_lpp,
                    "Cb": _cb_for_dimensions(
                        displacement_volume_m3,
                        candidate_lpp,
                        breadth_m,
                        draft_m,
                    ),
                }
            )

    within_band = cb_min <= cb <= cb_max
    sensitivity_within_band = (
        all(cb_min <= item["Cb"] <= cb_max for item in cb_sensitivity)
        if cb_sensitivity
        else within_band
    )
    return {
        "id": scenario.get("id"),
        "role": scenario.get("role"),
        "selected_working_geometry": scenario.get("id") == working_id,
        "source": scenario.get("source"),
        "reported_dimensions": dimensions,
        "source_vessel_DWT_compatibility": dwt_compatibility,
        "derived": {
            "Lpp_m": lpp_m,
            "Lpp_method": lpp_method,
            "B_m": breadth_m,
            "draft_m": draft_m,
            "displacement_volume_m3": displacement_volume_m3,
            "block_coefficient_Cb": cb,
            "Lpp_over_B": lpp_m / breadth_m,
            "B_over_draft": breadth_m / draft_m,
            "Cb_screen_status": "within_band" if within_band else "outside_band",
            "ratio_sensitivity": cb_sensitivity,
            "all_sensitivity_cases_within_band": sensitivity_within_band,
        },
        "interpretation": scenario.get("reason"),
        "parameter_transfer_allowed": False,
        "MMG_coefficients_generated": False,
    }


def build_report(basis: dict[str, Any]) -> dict[str, Any]:
    if not isinstance(basis, dict):
        raise ValueError("design basis root must be a mapping")
    requirements = basis.get("target_requirements", {})
    displacement_mass_kg = _finite_positive(
        requirements.get("displacement_mass_kg"),
        "target_requirements.displacement_mass_kg",
    )
    density = _finite_positive(
        requirements.get("water_density_kg_m3", {}).get("value"),
        "target_requirements.water_density_kg_m3.value",
    )
    displacement_volume_m3 = displacement_mass_kg / density

    screening = basis.get("screening_rules", {}).get("block_coefficient", {})
    cb_min = _finite_positive(
        screening.get("min"), "screening_rules.block_coefficient.min"
    )
    cb_max = _finite_positive(
        screening.get("max"), "screening_rules.block_coefficient.max"
    )
    if cb_min >= cb_max:
        raise ValueError("block coefficient screening min must be below max")

    scenarios = basis.get("scenarios")
    if not isinstance(scenarios, list) or not scenarios:
        raise ValueError("design basis must contain at least one scenario")
    working_id = basis.get("working_geometry_candidate")
    scenario_ids = [item.get("id") for item in scenarios if isinstance(item, dict)]
    if working_id not in scenario_ids:
        raise ValueError("working_geometry_candidate must match a scenario id")

    evaluated = [
        evaluate_scenario(
            scenario,
            displacement_volume_m3,
            cb_min,
            cb_max,
            working_id,
            displacement_mass_kg,
        )
        for scenario in scenarios
    ]
    working = next(item for item in evaluated if item["selected_working_geometry"])
    return {
        "schema_version": 1,
        "status": "provisional_geometry_envelope_only",
        "target_displacement_mass_kg": displacement_mass_kg,
        "water_density_assumption_kg_m3": density,
        "target_displacement_volume_m3": displacement_volume_m3,
        "Cb_screening_band": [cb_min, cb_max],
        "working_geometry_candidate": working_id,
        "working_geometry_candidate_result": working,
        "scenarios": evaluated,
        "source_vessel_operating_references": basis.get(
            "source_vessel_operating_references", []
        ),
        "operating_reference_envelope": basis.get(
            "operating_reference_envelope"
        ),
        "decisions": {
            "DWT_used_as_displacement": False,
            (
                "source_registered_vessels_with_DWT_at_or_above_target_displacement_"
                "are_not_target_mass_candidates"
            ): True,
            "source_vessel_operating_references_available": bool(
                basis.get("source_vessel_operating_references")
            ),
            "hydrodynamic_derivatives_transferred": False,
            "propulsion_architecture_selected": False,
            "executable_target_MMG_configuration_created": False,
            "target_vessel_physical_validation_claimed": False,
        },
        "next_engineering_action": (
            "Use the selected geometry only as the provisional design point for "
            "empirical-prior and sensitivity studies. Keep N7, M1102 and any future "
            "target-ship coefficients in separate parameter sets."
        ),
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--basis", type=Path, default=DEFAULT_BASIS)
    parser.add_argument("--json-out", type=Path)
    args = parser.parse_args()

    try:
        basis = yaml.safe_load(args.basis.read_text(encoding="utf-8"))
        report = build_report(basis)
    except (OSError, yaml.YAMLError, ValueError) as exc:
        parser.error(str(exc))

    rendered = json.dumps(report, ensure_ascii=False, indent=2)
    print(rendered)
    if args.json_out:
        args.json_out.parent.mkdir(parents=True, exist_ok=True)
        args.json_out.write_text(rendered + "\n", encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
