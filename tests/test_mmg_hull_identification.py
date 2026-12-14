import numpy as np
import pytest

from shipnav.ship_model.mmg_hull_identification import (
    HullForceSamples,
    identify_mmg_hull_derivatives,
)


def _synthetic_samples(basis="vprime", count=500):
    rng = np.random.default_rng(20261209)
    lpp_m = 48.41
    surge = rng.uniform(3.0, 5.5, count)
    sway = rng.uniform(-1.0, 1.0, count)
    yaw_rate = rng.uniform(-0.025, 0.025, count)
    speed = np.hypot(surge, sway)
    vprime = sway / speed
    rprime = yaw_rate * lpp_m / speed
    lateral = (
        vprime
        if basis == "vprime"
        else np.arcsin(np.clip(vprime, -1.0, 1.0))
    )

    x_coefficients = {
        "intercept": -0.014,
        "X1": -0.052,
        "X2": 0.076,
        "X3": -0.001,
        "X4": 0.349,
    }
    y_coefficients = np.array([-0.058, 0.161, -0.345, -0.164, -1.417, -2.069])
    n_coefficients = np.array([-0.159, -0.076, -1.118, -0.024, -1.289, -0.369])

    x_h = (
        x_coefficients["intercept"]
        + x_coefficients["X1"] * lateral**2
        + x_coefficients["X2"] * lateral * rprime
        + x_coefficients["X3"] * rprime**2
        + x_coefficients["X4"] * lateral**4
    )
    design = np.column_stack(
        (
            lateral,
            rprime,
            lateral**3,
            lateral**2 * rprime,
            lateral * rprime**2,
            rprime**3,
        )
    )
    y_h = design @ y_coefficients
    n_h = design @ n_coefficients
    samples = HullForceSamples(
        surge_mps=surge,
        sway_midship_mps=sway,
        yaw_rate_radps=yaw_rate,
        x_h_prime=x_h,
        y_h_prime=y_h,
        n_h_prime=n_h,
    )
    return samples, lpp_m, x_coefficients, y_coefficients, n_coefficients


@pytest.mark.parametrize("basis", ["vprime", "beta"])
def test_mmg_hull_derivative_identification_recovers_noise_free_coefficients(basis):
    samples, lpp_m, x_expected, y_expected, n_expected = _synthetic_samples(basis)

    report = identify_mmg_hull_derivatives(samples, lpp_m=lpp_m, basis=basis)

    assert report["status"] == "identified"
    assert report["acceptance"]["all_equations_full_rank"] is True
    assert report["acceptance"]["all_equations_below_condition_limit"] is True
    coefficients = report["coefficients"]
    assert coefficients["R0_dash"] == pytest.approx(0.014, abs=1e-10)
    if basis == "vprime":
        assert coefficients["X_vv_dash"] == pytest.approx(x_expected["X1"], abs=1e-10)
        assert coefficients["X_vr_dash"] == pytest.approx(x_expected["X2"], abs=1e-10)
        assert coefficients["X_rr_dash"] == pytest.approx(x_expected["X3"], abs=1e-10)
        assert coefficients["X_vvvv_dash"] == pytest.approx(x_expected["X4"], abs=1e-10)
        assert coefficients["Y_v_dash"] == pytest.approx(y_expected[0], abs=1e-10)
        assert coefficients["N_r_dash"] == pytest.approx(n_expected[1], abs=1e-10)
    else:
        assert coefficients["X_beta_beta_dash"] == pytest.approx(x_expected["X1"], abs=1e-10)
        assert coefficients["X_beta_r_dash"] == pytest.approx(x_expected["X2"], abs=1e-10)
        assert coefficients["X_beta_beta_beta_beta_dash"] == pytest.approx(
            x_expected["X4"], abs=1e-10
        )
        assert coefficients["Y_beta_dash"] == pytest.approx(y_expected[0], abs=1e-10)
        assert coefficients["N_beta_dash"] == pytest.approx(n_expected[0], abs=1e-10)


def test_rank_deficient_straight_run_data_is_not_certified():
    count = 100
    samples = HullForceSamples(
        surge_mps=np.full(count, 4.0),
        sway_midship_mps=np.zeros(count),
        yaw_rate_radps=np.zeros(count),
        x_h_prime=np.full(count, -0.014),
        y_h_prime=np.zeros(count),
        n_h_prime=np.zeros(count),
    )

    report = identify_mmg_hull_derivatives(samples, lpp_m=48.41)

    assert report["status"] == "insufficient_excitation_or_ill_conditioned"
    assert report["acceptance"]["all_equations_full_rank"] is False
    assert report["acceptance"]["identified_parameters_authorized_for_target_config"] is False


def test_force_sample_vectors_must_have_matching_lengths():
    samples = HullForceSamples(
        surge_mps=np.ones(10),
        sway_midship_mps=np.ones(10),
        yaw_rate_radps=np.ones(10),
        x_h_prime=np.ones(10),
        y_h_prime=np.ones(10),
        n_h_prime=np.ones(9),
    )

    with pytest.raises(ValueError, match="equal length"):
        identify_mmg_hull_derivatives(samples, lpp_m=48.41)


def test_identification_rejects_nonpositive_length_and_low_sample_count():
    samples, lpp_m, *_ = _synthetic_samples(count=40)

    with pytest.raises(ValueError, match="lpp_m must be finite and positive"):
        identify_mmg_hull_derivatives(samples, lpp_m=0.0)

    with pytest.raises(ValueError, match="at least 50 samples"):
        identify_mmg_hull_derivatives(samples, lpp_m=lpp_m, minimum_samples=50)
