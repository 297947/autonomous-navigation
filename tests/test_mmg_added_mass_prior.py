import pytest

from shipnav.ship_model.mmg_added_mass_prior import (
    estimate_motora_added_mass_prior,
)


def _target_prior():
    return estimate_motora_added_mass_prior(
        lpp_m=48.41,
        breadth_m=9.0,
        draft_m=3.0,
        block_coefficient=0.7464097226,
        displacement_mass_kg=1_000_000.0,
        water_density_kg_m3=1025.0,
    )


def test_motora_chart_prior_returns_nondimensional_added_mass_ranges():
    report = _target_prior()
    coefficients = report["nondimensional_added_mass_coefficients"]

    assert report["status"] == "motora_chart_based_added_mass_prior"
    assert report["nondimensional_mass_scale"]["m_prime"] == pytest.approx(
        2.0 * (1_000_000.0 / 1025.0) / (48.41**2 * 3.0)
    )
    assert coefficients["m_x_prime"]["central"] == pytest.approx(0.01387665, abs=1e-7)
    assert coefficients["m_y_prime"]["central"] == pytest.approx(0.22202644, abs=1e-7)
    assert coefficients["J_z_prime"]["central"] == pytest.approx(0.009499, abs=1e-6)
    assert coefficients["m_x_prime"]["minimum"] < coefficients["m_x_prime"]["central"]
    assert coefficients["m_x_prime"]["central"] < coefficients["m_x_prime"]["maximum"]
    assert coefficients["m_y_prime"]["minimum"] < coefficients["m_y_prime"]["central"]
    assert coefficients["m_y_prime"]["central"] < coefficients["m_y_prime"]["maximum"]


def test_motora_added_mass_prior_keeps_yaw_gyration_as_separate_cross_reference():
    report = _target_prior()

    assert report["yaw_gyration_prior"]["status"] == (
        "separate_N7_M1102_cross_reference_not_Motora_chart_output"
    )
    assert report["nondimensional_added_mass_coefficients"]["J_z_over_I_zG"][
        "central"
    ] == pytest.approx((0.185 / 0.25) ** 2)


def test_motora_chart_prior_rejects_geometry_outside_original_chart_domain():
    with pytest.raises(ValueError, match="Cb is outside"):
        estimate_motora_added_mass_prior(
            lpp_m=48.41,
            breadth_m=9.0,
            draft_m=3.0,
            block_coefficient=0.95,
            displacement_mass_kg=1_000_000.0,
            water_density_kg_m3=1025.0,
        )

    with pytest.raises(ValueError, match="L/B is outside"):
        estimate_motora_added_mass_prior(
            lpp_m=120.0,
            breadth_m=9.0,
            draft_m=3.0,
            block_coefficient=0.7464097226,
            displacement_mass_kg=1_000_000.0,
            water_density_kg_m3=1025.0,
        )


def test_motora_chart_prior_rejects_inconsistent_cb_and_displacement_geometry():
    with pytest.raises(ValueError, match="Cb is inconsistent"):
        estimate_motora_added_mass_prior(
            lpp_m=48.41,
            breadth_m=9.0,
            draft_m=3.0,
            block_coefficient=0.60,
            displacement_mass_kg=1_000_000.0,
            water_density_kg_m3=1025.0,
        )
