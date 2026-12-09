"""Combine public hull-derivative and Motora added-mass priors for target design.

The result is a provisional parameter-prior package, not an executable MMG
configuration and not a physical identification of the target vessel.
"""

from __future__ import annotations

from itertools import product
from math import isfinite
from typing import Any

from shipnav.ship_model.mmg_added_mass_prior import estimate_motora_added_mass_prior
from shipnav.ship_model.mmg_empirical_prior import (
    PublicMMGPriorDataset,
    estimate_public_mmg_prior,
    reconstruct_raw_beta_derivatives,
)


def _positive(value: Any, name: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{name} must be numeric")
    result = float(value)
    if not isfinite(result) or result <= 0.0:
        raise ValueError(f"{name} must be finite and positive")
    return result


def build_target_mmg_prior_package(
    dataset: PublicMMGPriorDataset,
    lpp_m: float,
    breadth_m: float,
    draft_m: float,
    displacement_mass_kg: float,
    water_density_kg_m3: float,
    x_g_over_lpp_range: tuple[float, float] = (-0.01, 0.035),
) -> dict[str, Any]:
    """Combine the public S1-S20 hull prior and Motora added-mass prior.

    Raw beta-derivative ranges are generated from all eight corners of the
    m_x', m_y' and x_G/Lpp brackets. The central estimate uses the central
    added-mass readings and the midpoint of the x_G/Lpp interval.
    """
    length = _positive(lpp_m, "lpp_m")
    breadth = _positive(breadth_m, "breadth_m")
    draft = _positive(draft_m, "draft_m")
    mass = _positive(displacement_mass_kg, "displacement_mass_kg")
    density = _positive(water_density_kg_m3, "water_density_kg_m3")
    xg_min = float(x_g_over_lpp_range[0])
    xg_max = float(x_g_over_lpp_range[1])
    if not isfinite(xg_min) or not isfinite(xg_max) or xg_min > xg_max:
        raise ValueError("x_g_over_lpp_range must be a finite ordered pair")

    volume = mass / density
    cb = volume / (length * breadth * draft)
    target_features = {
        "L_over_B": length / breadth,
        "B_over_d": breadth / draft,
        "C_B": cb,
    }
    hull_prior = estimate_public_mmg_prior(dataset, target_features)
    added_mass_prior = estimate_motora_added_mass_prior(
        lpp_m=length,
        breadth_m=breadth,
        draft_m=draft,
        block_coefficient=cb,
        displacement_mass_kg=mass,
        water_density_kg_m3=density,
        x_g_over_lpp_range=(xg_min, xg_max),
    )

    source_effective = {
        name: values["weighted_mean"]
        for name, values in hull_prior[
            "source_effective_hull_coefficients"
        ].items()
    }
    added = added_mass_prior["nondimensional_added_mass_coefficients"]
    mx_values = added["m_x_prime"]
    my_values = added["m_y_prime"]
    mx_central = float(mx_values["central"])
    my_central = float(my_values["central"])
    xg_central = 0.5 * (xg_min + xg_max)

    central_source_raw = reconstruct_raw_beta_derivatives(
        source_effective,
        added_mass_x_prime=mx_central,
        added_mass_y_prime=my_central,
        x_G_over_L=xg_central,
    )
    central_raw = {
        "X_beta_r": -central_source_raw["X_beta_r"],
        "X_rr": central_source_raw["X_rr"],
        "Y_r": central_source_raw["Y_r"],
    }
    corner_values = []
    for mx, my, xg in product(
        (mx_values["minimum"], mx_values["maximum"]),
        (my_values["minimum"], my_values["maximum"]),
        (xg_min, xg_max),
    ):
        source_raw = reconstruct_raw_beta_derivatives(
            source_effective,
            added_mass_x_prime=float(mx),
            added_mass_y_prime=float(my),
            x_G_over_L=float(xg),
        )
        corner_values.append(
            {
                "X_beta_r": -source_raw["X_beta_r"],
                "X_rr": source_raw["X_rr"],
                "Y_r": source_raw["Y_r"],
            }
        )

    reconstructable = ("X_beta_r", "X_rr", "Y_r")
    raw_ranges = {
        name: {
            "central": float(central_raw[name]),
            "minimum": min(float(item[name]) for item in corner_values),
            "maximum": max(float(item[name]) for item in corner_values),
            "variation_source": (
                "Motora added-mass chart bracket and x_G/Lpp sensitivity corners; "
                "does not include empirical hull-prior dispersion"
            ),
        }
        for name in reconstructable
    }

    return {
        "schema_version": 1,
        "status": "provisional_empirical_parameter_prior_not_target_identification",
        "target_geometry": {
            "Lpp_m": length,
            "B_m": breadth,
            "draft_m": draft,
            "displacement_mass_kg": mass,
            "water_density_kg_m3": density,
            "displacement_volume_m3": volume,
            "Cb": cb,
            **target_features,
        },
        "hull_derivative_prior": {
            "source": "Yoshimura_2025_S1_S20_public_subset",
            "source_basis": hull_prior["source_effective_hull_coefficients"],
            "project_enu_effective_basis": hull_prior[
                "project_enu_effective_hull_coefficients"
            ],
            "raw_beta_derivative_reconstruction": raw_ranges,
            "reconstruction_inputs": {
                "m_x_prime": mx_values,
                "m_y_prime": my_values,
                "x_G_over_Lpp_range": [xg_min, xg_max],
            },
            "coordinate_conversion": (
                "The source effective terms are first decomposed using source-basis "
                "added masses; the reconstructed raw X_beta_r is then sign-reversed "
                "for project ENU, while X_rr and Y_r retain their signs."
            ),
            "other_beta_derivatives_remain_effective_or_empirical": (
                "Only X_beta_r, X_rr and Y_r are reconstructed from the combined "
                "published terms. Other terms retain the transformed empirical prior."
            ),
        },
        "added_mass_prior": added_mass_prior,
        "interaction_prior": hull_prior[
            "single_screw_single_rudder_interaction_priors"
        ],
        "applicability": {
            "propulsion_architecture": "single_propeller_single_rudder_conditional",
            "propulsion_architecture_confirmed": False,
            "water_domain": "deep_water_only",
            "inland_shallow_water_validated": False,
            "coastal_sea_trial_validated": False,
            "target_vessel_physical_validation": False,
            "target_configuration_updated": False,
        },
        "not_yet_supplied": [
            "zero-drift resistance and its speed dependence",
            "propeller open-water KT/KQ curves and operating map",
            "rudder geometry and actuator limits",
            "target-specific hull-propeller-rudder interaction validation",
            "target loading-condition mass moments and approved hydrostatics",
            "shallow-water and bank-effect coefficients",
        ],
        "uncertainty_note": (
            "Hull-prior weighted spread and added-mass chart brackets are separate "
            "uncertainty descriptors. They are not joint statistical confidence "
            "intervals and must not be collapsed into one sigma."
        ),
    }
