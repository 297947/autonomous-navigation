import numpy as np
import pytest

from shipnav.ship_model.mmg_inverse_dynamics import (
    AppendageForceSamples,
    MMGMassProperties,
    recover_hull_force_samples,
)


def _synthetic_history():
    time = np.linspace(0.0, 40.0, 401)
    surge = 4.2 + 0.15 * np.sin(0.17 * time)
    sway_midship = 0.35 * np.sin(0.31 * time)
    yaw_rate = 0.012 * np.cos(0.23 * time)
    mass = MMGMassProperties(
        mass_kg=1_000_000.0,
        added_mass_x_kg=35_000.0,
        added_mass_y_kg=180_000.0,
        inertia_zg_kgm2=2.0e8,
        added_inertia_z_kgm2=1.2e8,
        x_g_m=1.4,
    )
    x_prop = np.full(time.size, 120_000.0)
    y_prop = 2_000.0 * np.sin(0.13 * time)
    n_prop = 40_000.0 * np.cos(0.16 * time)
    x_rudder = 4_000.0 * np.sin(0.2 * time)
    y_rudder = 18_000.0 * np.sin(0.19 * time)
    n_rudder = 70_000.0 * np.cos(0.21 * time)

    surge_dot = np.gradient(surge, time, edge_order=2)
    sway_dot = np.gradient(sway_midship, time, edge_order=2)
    yaw_dot = np.gradient(yaw_rate, time, edge_order=2)
    total_x = (
        (mass.mass_kg + mass.added_mass_x_kg) * surge_dot
        - (mass.mass_kg + mass.added_mass_y_kg) * sway_midship * yaw_rate
        - mass.x_g_m * mass.mass_kg * yaw_rate**2
    )
    total_y = (
        (mass.mass_kg + mass.added_mass_y_kg) * sway_dot
        + (mass.mass_kg + mass.added_mass_x_kg) * surge * yaw_rate
        + mass.x_g_m * mass.mass_kg * yaw_dot
    )
    total_n = (
        (
            mass.inertia_zg_kgm2
            + mass.x_g_m**2 * mass.mass_kg
            + mass.added_inertia_z_kgm2
        )
        * yaw_dot
        + mass.x_g_m * mass.mass_kg * (sway_dot + surge * yaw_rate)
    )
    expected_hull = (
        total_x - x_prop - x_rudder,
        total_y - y_prop - y_rudder,
        total_n - n_prop - n_rudder,
    )
    return (
        time,
        surge,
        sway_midship,
        yaw_rate,
        mass,
        AppendageForceSamples(
            x_prop, y_prop, n_prop, x_rudder, y_rudder, n_rudder
        ),
        expected_hull,
    )


def test_inverse_dynamics_recovers_hull_force_residuals_in_midship_basis():
    time, surge, sway, yaw, mass, appendage, expected = _synthetic_history()
    result = recover_hull_force_samples(
        time,
        surge,
        sway,
        yaw,
        appendage,
        mass,
        lpp_m=48.41,
        draft_m=3.0,
        water_density_kg_m3=1025.0,
    )
    speed = np.hypot(surge, sway)
    force_scale = 0.5 * 1025.0 * 48.41 * 3.0 * speed**2

    assert result.diagnostics["sample_count"] == time.size
    assert np.allclose(
        result.hull_force_samples.x_h_prime,
        expected[0] / force_scale,
        atol=1e-10,
    )
    assert np.allclose(
        result.hull_force_samples.y_h_prime,
        expected[1] / force_scale,
        atol=1e-10,
    )
    assert np.allclose(
        result.hull_force_samples.n_h_prime,
        expected[2] / (force_scale * 48.41),
        atol=1e-10,
    )


def test_inverse_dynamics_converts_cg_sway_to_midship_before_differentiation():
    time, surge, sway_midship, yaw, mass, appendage, _ = _synthetic_history()
    sway_cg = sway_midship + mass.x_g_m * yaw

    result = recover_hull_force_samples(
        time,
        surge,
        sway_cg,
        yaw,
        appendage,
        mass,
        lpp_m=48.41,
        draft_m=3.0,
        water_density_kg_m3=1025.0,
        sway_reference="cg",
    )

    assert result.diagnostics["sway_reference_output"] == "midship"
    assert np.allclose(
        result.hull_force_samples.sway_midship_mps,
        sway_midship,
        atol=1e-12,
    )


def test_inverse_dynamics_rejects_nonmonotonic_time_and_length_mismatch():
    time, surge, sway, yaw, mass, appendage, _ = _synthetic_history()

    bad_time = time.copy()
    bad_time[100] = bad_time[99]
    with pytest.raises(ValueError, match="strictly increasing"):
        recover_hull_force_samples(
            bad_time,
            surge,
            sway,
            yaw,
            appendage,
            mass,
            lpp_m=48.41,
            draft_m=3.0,
            water_density_kg_m3=1025.0,
        )

    with pytest.raises(ValueError, match="equal length"):
        recover_hull_force_samples(
            time,
            surge[:-1],
            sway,
            yaw,
            appendage,
            mass,
            lpp_m=48.41,
            draft_m=3.0,
            water_density_kg_m3=1025.0,
        )
