# MMG hull-derivative identification pipeline

**Status:** identification core and synthetic recovery tests implemented. No target-vessel coefficients have been identified because no target-vessel force-separated trial dataset exists.

## 1. Purpose

The project now has a reusable least-squares estimator for the 16 standard 3-DOF MMG hull derivatives plus the longitudinal resistance intercept. It supports two explicitly distinct polynomial bases:

- `vprime`: (v'=v_m/U), matching the ShipMMG-style coefficient names in the target template;
- `beta`: (\\beta=\sin^{-1}(v_m/U)), matching the M1102 thesis Table 35 basis.

The bases are not interchangeable. The selected basis must match the source equation and the data preprocessing.

**Coordinate convention:** the estimator's input vectors and force residuals use the project body axes (x) forward, (y) port-positive, and positive yaw to port. With this convention, (\\betaeta=\sin^{-1}(v_m/U)) is consistent with the standard MMG drift-angle definition when converted from the usual starboard-positive body axis. The yaw-rate sign and all three force signs must be transformed together before fitting; never flip sway alone.


## 2. Input contract

CSV columns:

| Column | Meaning | Unit |
|---|---|---|
| `surge_mps` | surge velocity at the declared body reference | m/s |
| `sway_midship_mps` | midship lateral velocity | m/s |
| `yaw_rate_radps` | yaw rate | rad/s |
| `x_h_prime` | nondimensional hull surge force | - |
| `y_h_prime` | nondimensional hull sway force | - |
| `n_h_prime` | nondimensional hull yaw moment | - |

The three hull-force columns must already be isolated from propeller and rudder forces and normalized with one consistent MMG convention. They are not raw GPS/IMU channels. For free-running trial data, a preprocessing stage must first use measured accelerations, mass/added-mass assumptions and appendage-force models to reconstruct the hull-force residual. That preprocessing uncertainty must be propagated into the coefficient report.

A header-only template is provided at `data/templates/mmg_hull_force_identification_template.csv`.

## 3. Regression model

Define (U=\sqrt{u^2+v_m^2}), (v'=v_m/U), and (r'=rL_{pp}/U). Select either (q=v') or (q=\beta=\sin^{-1}(v')).

The fitted nondimensional hull polynomials are:

[
X'_H = c_0 + X'_{qq}q^2 + X'_{qr}qr' + X'_{rr}r'^2 + X'_{qqqq}q^4
]

[
Y'_H = Y'_q q + Y'_r r' + Y'_{qqq}q^3 + Y'_{qqr}q^2r' + Y'_{qrr}qr'^2 + Y'_{rrr}r'^3
]

[
N'_H = N'_q q + N'_r r' + N'_{qqq}q^3 + N'_{qqr}q^2r' + N'_{qrr}qr'^2 + N'_{rrr}r'^3
]

For the common printed form (X'_H=-R'_0+...), the estimator reports (R'_0=-c_0) and preserves (c_0) explicitly. This is deliberate: source tables differ in whether the resistance coefficient is stored as a positive magnitude or a signed force contribution.

## 4. Identifiability and acceptance

The estimator reports, for each equation:
- design-matrix rank and number of terms;
- singular values and condition number;
- residual RMSE;
- least-squares standard errors when the matrix is full rank;
- drift/yaw excitation range and the four beta/r-prime sign-quadrant sample counts.

A result is labelled `identified` only when all three equation matrices are full rank and below the configured condition-number limit. This is a numerical identifiability gate, not physical validation. The report explicitly sets `identified_parameters_authorized_for_target_config=false`.

Straight runs alone cannot identify the manoeuvring derivatives. The data campaign must excite positive and negative drift and yaw combinations. PMM/CMT data are preferred for force separation; free-running data require a documented inverse-dynamics preprocessing model.

## 5. Run

```bash
python scripts/identify_mmg_hull_derivatives.py \
  --csv data/trials/target_hull_force_samples.csv \
  --lpp-m 48.41 \
  --basis vprime \
  --json-out results/target_hull_derivative_identification.json
```

Use `--basis beta` only when the source model and force data are explicitly defined in the beta basis. Use `--require-identified` in a gated workflow to fail when excitation is insufficient or the regression is ill-conditioned.

## 6. Verification status

The estimator is tested against deterministic synthetic data generated from known coefficient sets in both bases. The tests verify coefficient recovery, resistance-intercept sign, rank-deficiency rejection and invalid sample-vector handling.

This synthetic recovery test validates the regression implementation only. It does not constitute target-vessel identification or independent hydrodynamic validation.


## 7. Trial time history to hull-force residual preprocessing

A preceding inverse-dynamics stage is now implemented in `src/shipnav/ship_model/mmg_inverse_dynamics.py`, with CLI `scripts/recover_mmg_hull_forces.py`.

It accepts time, surge, sway, yaw rate and separately supplied propeller/rudder force components. It:
1. converts CG sway to midship sway when requested;
2. computes velocity derivatives from the time stamps;
3. evaluates the 3-DOF MMG rigid-body/added-mass equations;
4. subtracts propeller and rudder forces/moments;
5. nondimensionalizes the remaining hull-force residuals;
6. writes a CSV accepted by the hull-derivative estimator.

The appendage-force input template is `data/templates/mmg_trial_appendage_force_template.csv`.

The preprocessing is intentionally fail-closed about missing physics: mass, added masses, yaw inertia, density, geometry and appendage forces must be supplied. Appendage forces must be measured or generated by an independently justified propeller/rudder model. The current derivative operation uses `numpy.gradient`; noisy time histories require filtering and uncertainty analysis before the output is suitable for identification.

Example sequence:

```bash
python scripts/recover_mmg_hull_forces.py \
  --csv data/trials/target_trial_with_appendage_forces.csv \
  --force-csv-out results/target_hull_force_samples.csv \
  --lpp-m 48.41 --draft-m 3.0 --rho-kg-m3 1025 \
  --mass-kg 1000000 --added-mass-x-kg 35000 \
  --added-mass-y-kg 180000 --inertia-zg-kgm2 2.0e8 \
  --added-inertia-z-kgm2 1.2e8 --xg-m 1.4
python scripts/identify_mmg_hull_derivatives.py \
  --csv results/target_hull_force_samples.csv \
  --lpp-m 48.41 --basis vprime \
  --json-out results/target_hull_derivative_identification.json
```

The numerical values in this example are placeholders for command syntax only; they are not target-vessel mass properties. The target model remains blocked until the corresponding values are sourced or identified with uncertainty.
