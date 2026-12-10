"""Shared target geometry and Holtrop-Mennen scenario construction.

Kept in the installable shipnav package so CLI scripts never import one another
through the repository's scripts/ directory.
"""

from __future__ import annotations

from itertools import product
from pathlib import Path

import yaml

from shipnav.ship_model.holtrop_mennen_1984 import HoltropMennen1984Parameters

DEFAULT_DESIGN_BASIS = Path(
    "data/reference_vessels/target_cargo_1000t_design_basis/design_envelope.yaml"
)
SPEED_GRID_MPS = (2.0, 2.5, 3.0, 3.5, 4.0, 4.5, 5.0, 5.5, 6.0)
CM_VALUES = (0.96, 0.98, 0.99)
CWP_VALUES = (0.85, 0.90, 0.95)
LCB_VALUES_PERCENT = (-2.0, 0.0, 2.0)
STERN_SHAPE_VALUES = (0.0, 10.0)
BULB_AREAS_M2 = (0.0, 4.0)


def derive_density_loading_condition(
    geometry: dict[str, float],
    water_density_kg_m3: float,
) -> dict[str, float]:
    """Adjust displacement volume and draft for the same mass in another water density.

    The hull form is held fixed: Lpp, breadth and Cb remain unchanged. For a
    fixed displacement mass, the displacement volume changes as 1/rho and the
    equilibrium draft is recalculated from Delta = rho * Lpp * B * T * Cb.
    """
    density = float(water_density_kg_m3)
    if density <= 0.0:
        raise ValueError("water_density_kg_m3 must be positive")
    required = (
        "Lpp_m",
        "B_m",
        "draft_m",
        "displacement_mass_kg",
        "water_density_kg_m3",
        "displacement_volume_m3",
        "Cb",
    )
    missing = [name for name in required if name not in geometry]
    if missing:
        raise ValueError(f"geometry is missing hydrostatic fields: {missing}")

    lpp = float(geometry["Lpp_m"])
    breadth = float(geometry["B_m"])
    mass = float(geometry["displacement_mass_kg"])
    cb = float(geometry["Cb"])
    if min(lpp, breadth, mass, cb) <= 0.0:
        raise ValueError("Lpp, breadth, displacement mass and Cb must be positive")

    volume = mass / density
    draft = volume / (lpp * breadth * cb)
    result = dict(geometry)
    result.update(
        {
            "draft_m": draft,
            "water_density_kg_m3": density,
            "displacement_volume_m3": volume,
        }
    )
    result["hydrostatic_density_adjustment"] = {
        "reference_density_kg_m3": float(geometry["water_density_kg_m3"]),
        "reference_draft_m": float(geometry["draft_m"]),
        "reference_displacement_volume_m3": float(
            geometry["displacement_volume_m3"]
        ),
        "adjustment_method": (
            "fixed_displacement_mass_and_hull_form_constant_Cb; "
            "recalculate volume=mass/rho and draft=volume/(Lpp*B*Cb)"
        ),
    }
    return result


def load_target_geometry(
    path: Path,
    scenario_id: str | None = None,
) -> dict[str, float]:
    """Load target geometry and derive displacement volume and block coefficient."""
    basis = yaml.safe_load(path.read_text(encoding="utf-8"))
    if not isinstance(basis, dict):
        raise ValueError("design basis root must be a mapping")
    selected_id = scenario_id or basis.get("working_geometry_candidate")
    scenario = next(
        (
            item
            for item in basis.get("scenarios", [])
            if item.get("id") == selected_id
        ),
        None,
    )
    if scenario is None:
        raise ValueError(f"design scenario not found: {selected_id}")
    dimensions = scenario.get("reported_dimensions", {})
    assumptions = scenario.get("assumptions", {})
    if "lpp_m" in dimensions:
        lpp = float(dimensions["lpp_m"])
    else:
        lpp = (
            float(dimensions["length_m"])
            * float(assumptions["lpp_to_reported_length_ratio"])
        )
    breadth = float(dimensions["breadth_m"])
    draft = float(dimensions["draft_m"])
    target = basis["target_requirements"]
    mass = float(target["displacement_mass_kg"])
    density = float(target["water_density_kg_m3"]["value"])
    volume = mass / density
    cb = volume / (lpp * breadth * draft)
    return {
        "Lpp_m": lpp,
        "B_m": breadth,
        "draft_m": draft,
        "displacement_mass_kg": mass,
        "water_density_kg_m3": density,
        "displacement_volume_m3": volume,
        "Cb": cb,
    }


def build_target_scenarios(
    geometry: dict[str, float],
) -> list[HoltropMennen1984Parameters]:
    """Build the declared 108-case Holtrop hull-form scenario grid."""
    scenarios = []
    for cm, cwp, lcb, stern, bulb_area in product(
        CM_VALUES,
        CWP_VALUES,
        LCB_VALUES_PERCENT,
        STERN_SHAPE_VALUES,
        BULB_AREAS_M2,
    ):
        scenarios.append(
            HoltropMennen1984Parameters(
                lpp_m=geometry["Lpp_m"],
                breadth_m=geometry["B_m"],
                draft_m=geometry["draft_m"],
                displacement_volume_m3=geometry["displacement_volume_m3"],
                block_coefficient=geometry["Cb"],
                midship_coefficient=cm,
                waterplane_area_coefficient=cwp,
                lcb_percent_lwl=lcb,
                stern_shape_factor=stern,
                bulb_transverse_area_m2=bulb_area,
                bulb_center_height_m=(
                    0.0 if bulb_area == 0.0 else 0.2 * geometry["draft_m"]
                ),
                transom_area_m2=0.0,
                appendage_wetted_area_m2=0.0,
                appendage_form_factor=1.5,
                water_density_kg_m3=geometry["water_density_kg_m3"],
                kinematic_viscosity_m2_s=1.19e-6,
                forward_draft_m=geometry["draft_m"],
            )
        )
    return scenarios
