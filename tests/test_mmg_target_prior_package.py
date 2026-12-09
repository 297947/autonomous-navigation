from pathlib import Path

import pytest
import yaml

from scripts.build_target_mmg_prior_package import load_geometry
from shipnav.ship_model.mmg_empirical_prior import load_public_mmg_prior_dataset
from shipnav.ship_model.mmg_target_prior_package import build_target_mmg_prior_package

DESIGN_BASIS = Path(
    "data/reference_vessels/target_cargo_1000t_design_basis/design_envelope.yaml"
)


def test_combined_target_prior_package_closes_hull_and_added_mass_prior_chain():
    geometry = load_geometry(DESIGN_BASIS)
    dataset = load_public_mmg_prior_dataset()
    report = build_target_mmg_prior_package(
        dataset,
        lpp_m=geometry["lpp_m"],
        breadth_m=geometry["breadth_m"],
        draft_m=geometry["draft_m"],
        displacement_mass_kg=geometry["displacement_mass_kg"],
        water_density_kg_m3=geometry["water_density_kg_m3"],
    )

    assert report["status"] == (
        "provisional_empirical_parameter_prior_not_target_identification"
    )
    assert report["target_geometry"]["Cb"] == pytest.approx(0.7464097226)
    assert report["hull_derivative_prior"]["project_enu_effective_basis"]
    assert report["added_mass_prior"]["nondimensional_added_mass_coefficients"]
    raw = report["hull_derivative_prior"]["raw_beta_derivative_reconstruction"]
    assert set(raw) == {"X_beta_r", "X_rr", "Y_r"}
    for item in raw.values():
        assert item["minimum"] <= item["central"] <= item["maximum"]

    source = report["hull_derivative_prior"]["source_basis"]
    added = report["added_mass_prior"]["nondimensional_added_mass_coefficients"]
    my_prime = added["m_y_prime"]["central"]
    mx_prime = added["m_x_prime"]["central"]
    xg_central = 0.5 * sum(
        report["hull_derivative_prior"]["reconstruction_inputs"][
            "x_G_over_Lpp_range"
        ]
    )
    assert raw["X_beta_r"]["central"] == pytest.approx(
        -(
            source["X_beta_r_minus_m_y"]["weighted_mean"]
            + my_prime
        )
    )
    assert raw["X_rr"]["central"] == pytest.approx(
        source["X_rr_plus_xG_m_y"]["weighted_mean"]
        - xg_central * my_prime
    )
    assert raw["Y_r"]["central"] == pytest.approx(
        source["Y_r_minus_m_x"]["weighted_mean"] + mx_prime
    )
    assert report["applicability"]["propulsion_architecture_confirmed"] is False
    assert report["applicability"]["target_configuration_updated"] is False


def test_combined_target_prior_keeps_xg_and_added_mass_uncertainty_separate():
    geometry = load_geometry(DESIGN_BASIS)
    report = build_target_mmg_prior_package(
        load_public_mmg_prior_dataset(),
        lpp_m=geometry["lpp_m"],
        breadth_m=geometry["breadth_m"],
        draft_m=geometry["draft_m"],
        displacement_mass_kg=geometry["displacement_mass_kg"],
        water_density_kg_m3=geometry["water_density_kg_m3"],
        x_g_over_lpp_range=(-0.02, 0.04),
    )

    reconstruction = report["hull_derivative_prior"]["reconstruction_inputs"]
    assert reconstruction["x_G_over_Lpp_range"] == [-0.02, 0.04]
    assert report["uncertainty_note"].startswith("Hull-prior weighted spread")


def test_combined_target_prior_rejects_invalid_geometry_and_xg_range():
    geometry = load_geometry(DESIGN_BASIS)
    dataset = load_public_mmg_prior_dataset()

    with pytest.raises(ValueError, match="finite ordered pair"):
        build_target_mmg_prior_package(
            dataset,
            lpp_m=geometry["lpp_m"],
            breadth_m=geometry["breadth_m"],
            draft_m=geometry["draft_m"],
            displacement_mass_kg=geometry["displacement_mass_kg"],
            water_density_kg_m3=geometry["water_density_kg_m3"],
            x_g_over_lpp_range=(0.04, -0.01),
        )

    with pytest.raises(ValueError, match="L/B is outside"):
        block_coefficient = 0.7464
        build_target_mmg_prior_package(
            dataset,
            lpp_m=120.0,
            breadth_m=9.0,
            draft_m=3.0,
            displacement_mass_kg=(
                block_coefficient * 120.0 * 9.0 * 3.0 * 1025.0
            ),
            water_density_kg_m3=1025.0,
        )


def test_committed_combined_prior_summary_matches_recomputed_values():
    summary_path = Path(
        "data/reference_vessels/target_cargo_1000t_design_basis/mmg_prior_package_summary.yaml"
    )
    summary = yaml.safe_load(summary_path.read_text(encoding="utf-8"))
    geometry = load_geometry(DESIGN_BASIS)
    report = build_target_mmg_prior_package(
        load_public_mmg_prior_dataset(),
        lpp_m=geometry["lpp_m"],
        breadth_m=geometry["breadth_m"],
        draft_m=geometry["draft_m"],
        displacement_mass_kg=geometry["displacement_mass_kg"],
        water_density_kg_m3=geometry["water_density_kg_m3"],
    )

    assert summary["status"] == report["status"]
    assert summary["target_geometry"]["Cb"] == pytest.approx(
        report["target_geometry"]["Cb"], abs=1e-9
    )
    for name in ("m_x_prime", "m_y_prime", "J_z_prime"):
        assert summary["added_mass_prior"][name]["central"] == pytest.approx(
            report["added_mass_prior"]["nondimensional_added_mass_coefficients"][
                name
            ]["central"],
            abs=1e-9,
        )
    for name in ("X_beta_r_project_ENU", "X_rr_project_ENU", "Y_r_project_ENU"):
        field = {
            "X_beta_r_project_ENU": "X_beta_r",
            "X_rr_project_ENU": "X_rr",
            "Y_r_project_ENU": "Y_r",
        }[name]
        assert summary["raw_beta_derivative_reconstruction"][name]["central"] == (
            pytest.approx(
                report["hull_derivative_prior"]["raw_beta_derivative_reconstruction"][
                    field
                ]["central"],
                abs=1e-9,
            )
        )
