# Conditional 1,000 t target-cargo MMG sensitivity study

**Status:** conditional single-propeller/single-rudder model implemented and integrated into CI. This is an empirical engineering sensitivity study, not target-vessel identification or physical validation.

## 1. Purpose

The provisional target geometry, public MMG prior, Motora added-mass prior, Holtrop resistance envelope and Wageningen B-series propeller model are now coupled into a complete 3-DOF single-screw/single-rudder MMG simulation path.

This removes the software dependency on receiving a complete target-ship parameter file before the manoeuvring simulator can be exercised. It does **not** remove the physical-data gap.

## 2. Working geometry

- displacement mass: 1,000 t (project requirement);
- density assumption: 1,025 kg/m³;
- displacement volume: 975.61 m³;
- Lpp: 48.41 m (VIWA 650 DWT reported length × assumed 0.94);
- B: 9.0 m;
- draft: 3.0 m;
- Cb: 0.7464 (derived).

## 3. Conditional single-screw/single-rudder assumptions

| Input | Current scenario | Evidence/status |
|---|---:|---|
| Propeller architecture | one fixed-pitch propeller | conditional branch only; target architecture unresolved |
| Propeller series | Wageningen B-series | public open-water regression |
| Blade count | 4 | N7 cross-reference |
| Expanded area ratio | 0.673 | N7 Table 1 cross-reference |
| Pitch/diameter | 0.942 | N7 secondary/ITTC cross-reference; not target measurement |
| Diameter | sampled Dp/d prior × target draft | Yoshimura S1-S20 empirical prior |
| Propeller x/Lpp | -0.47 | N7/M1102 position cross-reference |
| Propeller wake | sample-specific constant wP0 | derived from Yoshimura empirical interaction prior |
| Propeller thrust deduction tP | median of Heckscher, Danckwardt and Holtrop-Mennen correlations | empirical formula scenario, not measurement |
| Rudder area | 5/(56.85×3.14) × Lpp × draft | N7 rudder-area ratio scaled to target geometry |
| Rudder aspect ratio | 1.5 | explicit engineering assumption |
| Rudder x/Lpp | -0.50 | N7/M1102 cross-reference |
| Rudder rate | 2.5 deg/s | N7 actuator cross-reference |
| Rudder interaction | sample-specific one-tR, aH, xH/L, epsilon, kx, gammaR±, lR/L | Yoshimura S1-S20 single-rudder prior |
| Rudder slipstream area ratio eta | Dp/rudder height | standard MMG geometric relation |

The source Yoshimura parameter (k_x) is mapped to the backend's (kappa) slipstream velocity correction factor. The rudder area and aspect ratio remain design assumptions; the backend does not represent a Becker flap rudder.

## 4. Resistance and nominal propulsion point

A median case is selected from the 108-case Holtrop-Mennen hull-form scenario grid. A speed-dependent positive resistance coefficient (R'_0(U)) is built over 0.5–7.0 m/s so the manoeuvring simulation remains inside the resistance curve domain as the ship slows in a turn.

For each joint MMG prior sample, the nominal shaft rate is solved at 4.5 m/s (about 8.75 kn) using:
- the median Holtrop-Mennen resistance at that speed;
- the sample-specific propeller diameter and wake;
- the sample-specific thrust deduction;
- the Wageningen B-series (K_T(J)), (K_Q(J)) curve;
- relative rotative and shaft efficiencies of 0.99 as explicit assumptions.

The initial straight-ahead force balance is recorded in the output and tested. The simulation then holds shaft rate constant and applies a rate-limited rudder command. There is no engine governor, CPP pitch controller, gearbox map or autopilot controller in this scenario.

## 5. Ensemble and manoeuvres

The CI run uses a reproducible 12-sample subset of the 1,000-draw joint prior ensemble:
- seed: 20261210;
- RK4 timestep: 0.05 s;
- nominal speed: 4.5 m/s;
- simulation duration: 120 s;
- 35° starboard and port turning circles;
- 10°/10° starboard-first zig-zag;
- 20°/20° starboard-first zig-zag.

The report provides per-sample source-case identity, propeller diameter, wake, thrust deduction, nominal shaft rate/power, rudder geometry, manoeuvring indices and 5th/50th/95th percentile summaries.

Tail-10-second means are reported as tail statistics. A separate 5% change check between adjacent 10-second windows indicates whether the final speed and yaw-rate are sufficiently stationary to be treated as pseudo-steady. Do not call a tail statistic a steady-state result when this convergence check fails.

## 6. Interpretation boundary

The output status is `conditional_single_screw_single_rudder_sensitivity_not_target_validation`.

It is suitable for:
- testing the end-to-end MMG code path with a traceable set of public priors;
- identifying which uncertain coefficients dominate simulated manoeuvring response;
- checking numerical stability and sensitivity to hull/added-mass/interaction samples;
- defining the target-specific data needed to narrow the prior.

It is not suitable for:
- claiming that the target ship is single-screw/single-rudder;
- declaring the target rudder or propeller dimensions;
- predicting operational turning-circle compliance;
- using the simulated manoeuvre indices as measured target data;
- claiming shallow-water, bank, wind or current validity.

The target ShipMMG configuration remains null-valued. Do not copy this conditional scenario into the executable target parameter file.

## 7. Reproduction

```bash
python scripts/run_target_conditional_mmg_sensitivity.py \
  --sample-count 12 \
  --seed 20261210 \
  --dt-s 0.05 \
  --duration-s 120 \
  --json-out results/target_cargo_1000t_conditional_mmg_sensitivity.json
```

The run is part of the GitHub Actions target-vessel report artifact. Unit tests verify model construction from a joint prior sample, one-step finite integration, and nominal straight-ahead propeller/resistance force balance.


## 7. Published-formula versus S1-S20 kNN model-form sensitivity

The prior cross-check identified a material discrepancy in the linear sway derivative:
- 2025 published merchant-ship formula: project-ENU (Y'_{\beta}=-0.37508);
- geometry-weighted S1-S20 kNN mean: project-ENU (Y'_{\beta}=-0.30669);
- relative difference: about 22.3%.

The formula and S1-S20 subset are related to the same Yoshimura captive-test database, so this is not independent external validation. It is nevertheless a model-form difference that should not be hidden inside one averaged coefficient.

The conditional MMG runner now supports two paired branches using the same 12 sampled joint prior cases and the same random seed:
1. `knn_s1_s20`: each sample uses its selected source-case Y-beta value;
2. `yoshimura_2025_formula`: only Y-beta is replaced by the published 2025 even-keel merchant-ship formula value; every other sampled coefficient, added-mass value, interaction parameter, resistance case, propeller and rudder assumption remains unchanged.

This is deliberately a **Y-beta-only model-form experiment**. It isolates the effect of the known discrepancy instead of silently replacing several coefficients at once. The result should be compared using paired per-sample turning and zig-zag indices. It remains conditional sensitivity, not target-vessel validation.

CI produces two separate reports:
- `results/target_cargo_1000t_conditional_mmg_sensitivity.json`;
- `results/target_cargo_1000t_conditional_mmg_sensitivity_formula_ybeta.json`.

Do not average the two Y-beta values. Preserve both model-form branches until target-specific force or manoeuvring data can discriminate between them.


## 8. Paired Y-beta branch comparison and acceptance

A paired post-processing tool is now included:
`scripts/compare_target_mmg_ybeta_branches.py`.

It pairs records by sample ID and verifies that the following inputs remain unchanged between the kNN and formula runs: propeller diameter, wake, thrust deduction, nominal shaft rate/power, rudder area and rudder height. It then calculates per-sample differences and ensemble summaries for:
- 35° starboard and port turning-circle advance, tactical diameter, peak yaw rate and tail metrics;
- 10°/10° and 20°/20° starboard-first zig-zag timing and overshoot angles.

The CI comparison uses identical sample count and random seed for both runs and fails if non-Y-beta inputs change. The paired report is:
`results/target_cargo_1000t_ybeta_model_form_comparison.json`.

The paired difference is a sensitivity to one published coefficient's model form. It is not an estimate of a probability distribution over the true target coefficient, because the formula and kNN subset are related sources and the target vessel has no independent trial data.


## 9. Paired Y-beta sensitivity result (2026-12-10)

The first paired CI run completed 12/12 samples in each branch. The comparator confirmed that propeller diameter, wake, thrust deduction, nominal shaft rate/power, rudder area and rudder height were unchanged between branches.

The 12 sampled kNN Y-beta values ranged from -0.367 to -0.290 (median -0.316). The 2025 published formula gives -0.375083. The coefficient-level difference is material, but its effect on the conditional manoeuvring indices is not uniform:

| Manoeuvre metric | kNN median | Formula-Y-beta median | Paired median change |
|---|---:|---:|---:|
| 35° starboard tactical diameter/Lpp | 2.875 | 2.897 | +2.12% |
| 35° port tactical diameter/Lpp | 2.445 | 2.483 | +1.97% |
| 35° starboard peak yaw rate | 2.531°/s | 2.511°/s | -0.90% |
| 10/10 first OSA | 5.58° | 5.37° | -5.69% |
| 10/10 second OSA | 11.57° | 10.89° | -11.14% |
| 20/20 first OSA | 16.23° | 15.68° | -4.90% |
| 20/20 second OSA | 24.03° | 23.18° | -2.84% |

The strongest effect in this first paired run is on the second overshoot angle of the 10/10 zig-zag. Turning-circle peak yaw rate changes by less than 1%, while tactical diameter changes by about 2%.

This supports a practical modelling decision: retain the formula and kNN Y-beta branches separately, and prioritize zig-zag manoeuvring data when designing a target-specific validation campaign. Do not average the coefficient values.

The complete paired result is committed at `results/target_cargo_1000t_ybeta_model_form_summary.json`; the full per-sample CI comparison remains available as an Actions artifact.
