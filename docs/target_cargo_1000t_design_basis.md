# Provisional 1,000 t displacement cargo-vessel design basis

**Status:** working geometry candidate established for engineering studies; not an identified real vessel and not a physically validated target-vessel model.

## 1. Decision

Use the **VIWA 650 DWT standard sea-river vessel dimensions as a geometry anchor**, not as a displacement conversion:

- source length: 51.50 m (the source does not explicitly identify this as Lpp);
- breadth: 9.0 m;
- draft: 3.0 m;
- assumed Lpp/source-length ratio: 0.94;
- provisional Lpp: 48.41 m;
- target displacement mass: 1,000,000 kg, supplied as the project requirement;
- provisional seawater density: 1,025 kg/m³;
- derived displacement volume: 975.61 m³;
- derived block coefficient: Cb = 0.7464.

The Lpp ratio is an engineering assumption, not a sourced vessel value. Its 0.92–0.96 sensitivity interval gives Cb = 0.763–0.731. The central geometry is a useful starting point for a full-bodied ordinary cargo/multipurpose hull and lies within the broad screening band 0.45–0.85.

**Do not call this the VIWA 650 DWT vessel.** It is a 1,000 t displacement design scenario using the VIWA class dimensions as a geometric anchor. The 650 t DWT class label is retained only to identify the source of the dimensions.

## 2. Geometry alternatives screened

All Cb values below are recalculated from the same 1,000 t displacement-mass requirement and 1,025 kg/m³ assumed density. None are measured values for the source vessels.

| Geometry anchor | Lpp basis | B | Draft | Derived Cb | Screening result |
|---|---:|---:|---:|---:|---|
| VIWA 650 DWT standard sea-river dimensions | 48.41 m (51.50 × 0.94 assumed) | 9.00 m | 3.00 m | 0.746 | Working candidate |
| Nawigator XXI official particulars | 54.13 m (reported official value) | 10.50 m | 3.15 m | 0.545 | Slender-hull sensitivity |
| MINH TUAN 02 registered 1,002 DWT shape | 49.99 m (53.75 × 0.93 assumed) | 8.59 m | 3.80 m | 0.598 | Registered cargo-shape sensitivity |
| VIWA 1,000 DWT standard sea-river dimensions | 75.91 m (80.75 × 0.94 assumed) | 10.50 m | 3.10 m | 0.395 | Rejected for 1,000 t displacement geometry |

The last row is an important control: a 1,000 DWT class vessel is not a 1,000 t displacement vessel. Its published length/breadth/draft combination produces an implausibly low Cb if forced to represent only 1,000 t displacement. We therefore do not use the VIWA 1,000 DWT dimensions as the working target geometry.

## 3. Sources and interpretation

1. JICA, *Future Vessel Size of the IWT Fleet*, Chapter 19, Table 19.1.8: VIWA standard 200/400/650/1,000 DWT sea-river dimensions. [Original report](https://openjicareport.jica.go.jp/pdf/11718418_02.pdf).
2. JICA, Chapter 19, Table 19.1.7: Vietnam Register 2000–2001 entries, including MINH TUAN 02 at 1,002 DWT, length 53.75 m, breadth 8.59 m and draft 3.80 m. This is a real cargo-vessel shape reference, but the table does not report its displacement mass or Lpp.
3. Nawigator XXI official particulars and Kulbiej (2021) N7 paper: used only for a slender-hull sensitivity geometry. The N7 Lpp source conflict is recorded separately in `data/reference_vessels/nawigator_xxi_n7/parameter_audit.yaml`.

## 4. What this enables now

The geometry candidate can be used immediately to:
- calculate nondimensional hull-form ratios and Cb;
- set a provisional principal-particular input for empirical MMG-prior studies;
- run geometry sensitivity over Lpp/length, breadth, draft and displacement;
- define separate single-screw/single-rudder, single-screw/twin-rudder and twin-screw/twin-rudder architecture branches without selecting one prematurely;
- plan the minimum additional data needed for PMM/CFD/system-identification calibration.

It does **not** supply:
- measured Lpp, LCB, LCG, displacement hydrostatics or mass moments for a real target ship;
- propeller count, diameter, pitch curve, shaft position or operating point;
- rudder number, type, area, profile, position or actuator limits;
- MMG hull derivatives, added masses or interaction coefficients;
- shallow-water/bank-effect coefficients or validation trials.

The target-vessel template `configs/ship_parameters.example.yaml` remains null-valued. Do not populate it with this design scenario or with N7/M1102 coefficients.

## 5. Reproducible calculation

Run:

```bash
python scripts/build_target_vessel_design_envelope.py \
  --json-out results/target_vessel_design_envelope.json
```

The script calculates displacement volume and Cb for each geometry branch, reports the Lpp/length sensitivity and flags the VIWA 1,000 DWT negative-control geometry. Regression tests cover the displacement/DWT distinction and the expected derived Cb values.

## 6. Next execution sequence

1. Use the VIWA 650 DWT shape anchor (Lpp 48.41 m, B 9.0 m, T 3.0 m, Cb 0.7464) as the provisional geometry input for the empirical-prior study.
2. Keep N7 and M1102 hull derivatives as separate comparison priors; do not average or splice their coefficients.
3. Build three propulsion/rudder architecture branches and keep all three unselected until a target drawing or ship record is found.
4. Add shallow-water correction as a separate environmental model layer, not as a change to deep-water hull derivatives.
5. Replace provisional geometry values only when a named vessel's approved hydrostatics or design drawing is obtained.


## 7. Propulsion/steering architecture work is now parallelized

Three candidate layouts are retained without selecting one:

1. **Single screw / single rudder** — direct standard-MMG architecture and the only one inside the documented Yoshimura et al. (2025) empirical database architecture.
2. **Single screw / twin rudder** — extended MMG with two separate rudder wrenches and twin-rudder inflow/interference.
3. **Twin screw / twin rudder** — extended MMG with two propeller thrust curves, independent shaft/pitch commands, differential thrust yaw moment and two rudder wrenches.

The JICA two-engine power entries (2 × 135 CV / 2 × 225 CV) do not determine propeller count. The architecture remains unresolved until a shaft-line/general-arrangement drawing or registry technical record is found.

Implementation progress:
- data/reference_vessels/target_cargo_1000t_design_basis/propulsion_architecture_matrix.yaml records the three branches and the primary data needed for each.
- src/shipnav/ship_model/propulsion_layout.py provides architecture-neutral actuator layouts and force/wrench aggregation in an explicit forward/port/positive-port-yaw convention.
- tests/test_propulsion_layout.py covers single and multiple actuators, symmetric thrust cancellation, differential-thrust yaw and rudder moment arms.

The new aggregation layer is not yet a complete twin-screw/twin-rudder MMG model. Propeller open-water curves, local inflow, rudder normal-force laws and hull/propeller/rudder interaction models remain architecture-specific and must be populated from the selected vessel's technical data or separately labelled empirical estimates.


## 8. Public empirical MMG prior is now available

The working geometry feature vector is inside the public S1-S20 merchant-ship database bounds:
- L/B ≈ 5.379;
- B/d = 3.000;
- Cb ≈ 0.7464.

The public subset is reproduced in `data/empirical_priors/yoshimura_2025_s1_s20_public_subset.csv`. The estimator in `src/shipnav/ship_model/mmg_empirical_prior.py` selects neighbour count using leave-one-out error and computes geometry-weighted priors for the 16 published effective hull-force coefficients. It also reports interaction and auxiliary geometry-ratio priors separately.

Important: three published terms are combined with added mass (`X_beta_r_minus_m_y`, `X_rr_plus_xG_m_y`, `Y_r_minus_m_x`). They are not raw MMG derivatives. The code preserves those names and only reconstructs raw beta derivatives if independently supplied m'x, m'y and xG/L are provided.

The data subset is restricted to single-propeller/single-rudder deep-water cases. It can support the corresponding provisional architecture branch only. It does not validate shallow-water or multi-actuator dynamics and does not select the target propulsion architecture.

Run:
```bash
python scripts/estimate_target_mmg_empirical_prior.py \
  --json-out results/target_cargo_1000t_empirical_mmg_prior.json
```


## 9. Combined provisional MMG prior package

The empirical hull prior and Motora added-mass prior are now combined by `scripts/build_target_mmg_prior_package.py`. The reproducible summary is stored at `data/reference_vessels/target_cargo_1000t_design_basis/mmg_prior_package_summary.yaml`.

Current added-mass prior for this geometry:
- (m'=0.27753);
- (m'_x=0.01388), chart bracket 0.01110–0.01665;
- (m'_y=0.22203), chart bracket 0.19427–0.24978;
- (J'_z=0.00950), chart bracket 0.00802–0.01110;
- (I'_{zG}) is a separate N7/M1102 cross-reference using (k_{zz}/L=0.24–0.26), not a Motora chart result.

The three Yoshimura added-mass-combined hull terms are decomposed in the original source convention before converting raw derivatives to project ENU. The resulting raw-prior sensitivity ranges are:
- (X'_{eta r}): -0.0441 to 0.0114, central -0.0163;
- (X'_{rr}): 0.0155 to 0.0267, central 0.0215;
- (Y'_r): 0.0615 to 0.0670, central 0.0643.

These ranges propagate only the Motora chart brackets and the assumed (x_G/L_{pp}) interval [-0.01, 0.035]. They do not include the separate Yoshimura empirical sample dispersion and are not confidence intervals.

The full JSON package is generated by CI as `results/target_cargo_1000t_mmg_prior_package.json`. It remains a deep-water, single-screw/single-rudder conditional prior. It is not an executable or validated target vessel model.


## 9. Joint MMG parameter-prior ensemble is implemented

The current empirical hull prior and Motora added-mass brackets are now combined into a reproducible scenario ensemble:
- one complete S1-S20 neighbour row is sampled using the geometry-weighted case weights, preserving the empirical within-case correlation among hull derivatives and interaction parameters;
- Motora chart brackets are sampled for (m_x/m), (m_y/m) and added yaw radius;
- the separate N7/M1102 (k_{zz}/L) bracket and declared (x_G/L) sensitivity interval are sampled;
- the three combined Yoshimura terms are reconstructed in their original source basis before transforming raw derivatives to project ENU;
- dimensional added masses and inertia terms are calculated for each draw;
- (D_p/d) is carried as a conditional single-screw geometry prior, not as a selected propeller specification.

Implementation:
- `src/shipnav/ship_model/mmg_prior_ensemble.py`
- `scripts/build_target_mmg_prior_ensemble.py`
- `tests/test_mmg_prior_ensemble.py`

The generator defaults to 1,000 deterministic draws with seed 20261209. It exports a JSON summary and a row-wise CSV for downstream Monte Carlo/sensitivity runs. The sample quantiles are engineering-scenario quantiles, not confidence intervals. The ensemble is conditional on single-propeller/single-rudder deep-water empirical data and is not a physically identified target vessel.

Run:
```bash
python scripts/build_target_mmg_prior_ensemble.py \
  --sample-count 1000 --seed 20261209
```


## 9. Published regression cross-check and implied propeller wake prior

The target prior is now checked against the direct Yoshimura 2025 even-keel formulas and the older 2011 Yoshimura-Masumoto interaction regressions. The implementation is in `src/shipnav/ship_model/mmg_yoshimura_regression.py`; the reproducible comparison is `scripts/compare_yoshimura_formula_vs_knn.py`.

At the current geometry, the 2025 formula and S1-S20 kNN prior agree closely for:
- (N'_{\beta}): 0.13014 vs 0.13073 in source absolute value;
- (Y'_r-m'_x): 0.05273 vs 0.05039;
- (N'_r): -0.05405 vs -0.05054;
- (1-t_R): 0.77082 vs 0.80848;
- (a_H): 0.43018 vs 0.39458;
- (x'_H): -0.416 vs -0.43273;
- (k_x): 0.555 vs 0.53175.

The largest mismatch is (Y'_{\beta}): the 2025 formula gives -0.37508 in project ENU, while the kNN prior gives -0.30669 (about 22.3% relative difference). Both estimates remain separate branches. This coefficient is now a priority in sensitivity analysis.

The kNN epsilon prior (mean 1.16116) can be inverted using the 2025 merchant-ship relation (epsilon=0.426/(1-w_P)+0.397), giving an implied (w_{P0}approx0.4425). The 1,000-draw joint ensemble now carries a distribution for (w_{P0}) (median 0.4614, q05 0.1728, q95 0.5985) and (1-w_R) (median 0.6398). These are empirical sensitivity scenarios derived from eight weighted source cases, not measured target-vessel values or confidence intervals.

This supplies a provisional nominal propeller wake fraction for a single-screw sensitivity branch. It does not supply the wake drift coefficients C1/C2, propeller KT/KQ curve, pitch, shaft rpm, or thrust deduction. The propulsion architecture remains unconfirmed and the target model is still not physically validated.

Durable comparison record:
- `data/reference_vessels/target_cargo_1000t_design_basis/published_formula_crosscheck.yaml`
- `data/reference_vessels/target_cargo_1000t_design_basis/mmg_prior_package_summary.yaml`
- `docs/mmg_published_formula_crosscheck.md`


## 9. Propeller open-water design envelope

The public S1-S20 nearest-case Dp/d ratio prior is now combined with the 3.0 m draft working geometry. It yields a central diameter of approximately 1.456 m and a neighbour-derived range of approximately 1.236–1.581 m. This is an empirical design prior, not a measured propeller diameter.

The Wageningen B-series polynomial model provides a 45-case fixed-pitch open-water sensitivity grid:
- Z=4, 5, 6;
- EAR=0.55, 0.70, 0.85;
- P/D=0.7, 0.9, 1.0, 1.1, 1.3.

The 39-term K_T and 47-term K_Q regressions are from Oosterveld & van Oossanen (1975), with an ITTC-1978 section-drag correction included for full-scale candidate curves. The actual target propeller type, diameter, RPM, CPP schedule and shaft count remain unresolved. None of these 45 curves is selected for the final target model.

See `docs/target_propeller_open_water_design_envelope.md` and run `scripts/build_target_propeller_open_water_envelope.py` to regenerate the curve set.


## 10. Deep-water resistance prior is now available

The working geometry now feeds a 108-case Holtrop–Mennen 1984 resistance envelope. The cases vary midship coefficient, waterplane coefficient, LCB, stern shape and bulb area, while retaining the 1,000 t displacement geometry.

Each case provides total calm-water resistance, effective power and a speed-dependent MMG R0-prime curve. This fills the first missing longitudinal resistance input for conditional single-screw MMG studies.

The curves are preliminary deep-water priors, not measured target resistance. Appendage and transom resistance are excluded until the target arrangement is known. Shallow-water/bank corrections remain a separate later layer.

See `docs/target_resistance_envelope_method.md` and run `scripts/build_target_holtrop_resistance_envelope.py`.
