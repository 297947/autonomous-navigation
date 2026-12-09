from pathlib import Path

import pytest
import yaml

from scripts.build_target_mmg_prior_package import load_geometry
from shipnav.ship_model.mmg_empirical_prior import load_public_mmg_prior_dataset
from shipnav.ship_model.mmg_prior_ensemble import generate_target_mmg_prior_ensemble

DESIGN_BASIS = Path(
    "data/reference_vessels/target_cargo_1000t_design_basis/design_envelope.yaml"
)


def _build(sample_count=100, seed=20261209):
    geometry = load_geometry(DESIGN_BASIS)
    dataset = load_public_mmg_prior_dataset()
    return generate_target_mmg_prior_ensemble(
        dataset,
        geometry=geometry,
        sample_count=sample_count,
        random_seed=seed,
    )


def test_prior_ensemble_is_reproducible_and_uses_only_nearest_source_cases():
    first = _build(sample_count=100, seed=1234)
    second = _build(sample_count=100, seed=1234)

    assert first["sample_count"] == 100
    assert first["random_seed"] == 1234
    assert first["samples"] == second["samples"]
    allowed = {item["case_id"] for item in first["source_neighbour_set"]}
    assert {item["source_case_id"] for item in first["samples"]} <= allowed


def test_prior_ensemble_preserves_physical_mass_and_added_mass_consistency():
    report = _build(sample_count=50)
    mass = report["target_geometry"]["displacement_mass_kg"]

    for sample in report["samples"]:
        properties = sample["mass_properties"]
        assert properties["m_kg"] == pytest.approx(mass)
        assert properties["m_x_kg"] == pytest.approx(
            properties["m_x_over_m"] * mass
        )
        assert properties["m_y_kg"] == pytest.approx(
            properties["m_y_over_m"] * mass
        )
        assert properties["J_z_kgm2"] == pytest.approx(
            mass
            * (
                properties["kappa_z1_over_lpp"]
                * report["target_geometry"]["Lpp_m"]
            )
            ** 2
        )
        assert properties["I_zG_kgm2"] == pytest.approx(
            mass
            * (
                properties["k_zz_over_lpp"]
                * report["target_geometry"]["Lpp_m"]
            )
            ** 2
        )


def test_prior_ensemble_reconstructs_raw_project_enu_coupled_derivatives():
    report = _build(sample_count=20)

    for sample in report["samples"]:
        source_case = sample["source_case_id"]
        raw = sample["raw_hull_derivatives_project_enu_beta_basis"]
        effective = sample["effective_hull_coefficients_project_enu"]
        mass = sample["mass_properties"]
        assert raw["X_beta_r"] == pytest.approx(
            -(
                effective["X_beta_r_plus_m_y"]
                * -1.0
                + 2.0 * (
                    mass["m_y_over_m"]
                    * report["target_geometry"]["displacement_mass_kg"]
                    / (
                        0.5
                        * report["target_geometry"]["water_density_kg_m3"]
                        * report["target_geometry"]["Lpp_m"] ** 2
                        * report["target_geometry"]["draft_m"]
                    )
                )
            ),
            rel=1e-7,
        )
        assert isinstance(source_case, str)
        assert "Y_r" in raw
        assert "X_rr" in raw


def test_prior_ensemble_marks_unresolved_rudder_ratio_and_architecture_scope():
    report = _build(sample_count=10)

    assert report["applicability"]["empirical_database_architecture"] == (
        "single_propeller_single_rudder"
    )
    assert report["applicability"]["target_vessel_physical_validation"] is False
    assert report["sampling_assumptions"]["A_R_over_Ld"].startswith("retained as a raw ratio")
    assert all(
        sample["auxiliary_geometry_ratios"]["A_R_scale_interpretation_confirmed"] is False
        for sample in report["samples"]
    )


def test_prior_ensemble_rejects_out_of_domain_geometry_and_invalid_sample_count():
    geometry = load_geometry(DESIGN_BASIS)
    dataset = load_public_mmg_prior_dataset()
    geometry["lpp_m"] = 100.0

    with pytest.raises(ValueError, match="outside the public empirical-prior feature domain"):
        generate_target_mmg_prior_ensemble(dataset, geometry, sample_count=10)

    geometry = load_geometry(DESIGN_BASIS)
    with pytest.raises(ValueError, match="sample_count must be positive"):
        generate_target_mmg_prior_ensemble(dataset, geometry, sample_count=0)
