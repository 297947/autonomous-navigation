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

The Cb values are recalculated hypothetically from the same 1,000 t displacement-mass requirement and 1,025 kg/m³ assumed density. They are not measured source-vessel Cb values. A source vessel whose reported DWT is at or above 1,000 t cannot itself have a displacement mass of 1,000 t, because displacement must also include positive lightship mass.

| Geometry anchor | Lpp basis | B | Draft | Derived Cb | Screening result |
|---|---:|---:|---:|---:|---|
| VIWA 650 DWT standard sea-river dimensions | 48.41 m (51.50 × 0.94 assumed) | 9.00 m | 3.00 m | 0.746 | Working candidate |
| Nawigator XXI official particulars | 54.13 m (reported official value) | 10.50 m | 3.15 m | 0.545 | Slender-hull sensitivity |
| MINH TUAN 02 / TRUNG NGHIA 02 (1,002 DWT) | 49.99 m (53.75 × 0.93 assumed) | 8.59 m | 3.80 m | 0.598* | Shape/operating reference only; actual vessel cannot be 1,000 t displacement |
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


## 9. New JICA operating references and DWT feasibility correction

A reinspection of the original JICA Chapter 19 tables exposed an important distinction: Table 19.1.6 and Table 19.1.7 report not only dimensions, but also operating speed and installed power.

### 9.1 Named real cargo-vessel reference: MINH TUAN 02

JICA Table 19.1.7 identifies MINH TUAN 02:
- 1,002 DWT;
- L = 53.75 m, B = 8.59 m, draft = 3.80 m;
- speed = 9.2 kn;
- reported power = 408 CV ≈ 300.08 kW;
- built 1998.

The public AIS identity record links the former name MINH TUAN 02 to **TRUNG NGHIA 02**, IMO 8954178, and identifies it as a general cargo ship built in 1998. [AIS identity cross-reference](https://www.aisfriends.com/vessels/TRUNG-NGHIA-02/8954178/1).

**Important correction:** because its DWT is 1,002 t, this actual vessel cannot be a 1,000 t displacement vessel. The Cb=0.598 shown in the comparison table is only the hypothetical coefficient obtained by forcing the same geometry to the project's 1,000 t displacement mass; it is not the actual vessel's Cb. The actual displacement must be greater than 1,002 t. Therefore this vessel is retained as a geometry and speed/power reference, not as a target-mass candidate.

### 9.2 Sea-river 1,000 DWT operational reference

JICA Table 19.1.6 (Ninh Binh Port) reports a 1,000 DWT sea-cum-river vessel:
- L = 73.7 m, B = 10.8 m, draft = 3.0 m;
- speed = 16.7 km/h ≈ 9.02 kn;
- two engines, each 225 CV; total reported installed power ≈ 330.97 kW.

The source reports two engines, but does **not** establish shaft count or propeller count. This record is therefore an operating-point reference only, not evidence for twin-screw architecture.

### 9.3 Additional registered sea-vessel operating points

JICA Table 19.1.7 also reports:
- QUOC VIET 09, 993 DWT: 8.8 kn, 428 CV ≈ 314.79 kW;
- QUANG VINH 07, 1,046 DWT: 10.0 kn, 408 CV ≈ 300.08 kW.

Across these selected near-1,000 DWT records, the observed speed reference span is approximately **8.8–10.0 kn**, and reported installed power is approximately **300–331 kW** for the selected ordinary cargo/sea-river examples. These are not statistical fleet limits and must not be copied as target-vessel requirements.

The machine-readable records are in `design_envelope.yaml` under `source_vessel_operating_references` and `operating_reference_envelope`. The design-envelope builder now checks whether a source vessel's reported DWT is below the target displacement mass; it flags the MINH TUAN 02 and VIWA 1,000 DWT entries as physically incompatible with a 1,000 t displacement interpretation.

### 9.4 Updated engineering use

- Keep VIWA 650 DWT dimensions as the working 1,000 t displacement geometry anchor: DWT 650 t is below the 1,000 t displacement target, so the interpretation is physically possible, though not verified as a real ship's loading condition.
- Use MINH TUAN 02 / TRUNG NGHIA 02 as a named 1,002 DWT general-cargo operating reference, not a 1,000 t displacement hull.
- Use the Ninh Binh 1,000 DWT sea-river example as a speed/power reference only.
- Use 8.8–10.0 kn and 300–331 kW as a preliminary comparison envelope for propulsion sensitivity studies, not as a fixed target requirement.
- Keep shaft/propeller/rudder architecture unresolved until a drawing or registry technical record is found.


## 11. Conditional propeller powering loop

The target now has an operating-point solver that couples Holtrop resistance, Wageningen B-series K_T/K_Q curves, and the Yoshimura wake/thrust-deduction priors. It solves J and derives shaft RPM, torque and shaft power. The full design envelope contains 10,935 candidate operating points across 2–6 m/s.

This enables a preliminary speed/power/propeller feasibility screen before a real target engine and shaft drawing are available. It remains a conditional single-screw/fixed-pitch branch and does not confirm the actual target architecture or select an executable target MMG configuration.

See `docs/target_propeller_powering_envelope.md`.


## 12. Inland freshwater hydrostatic loading condition

The reference geometry above is defined at the coastal seawater density assumption of 1,025 kg/m³: displacement volume 975.61 m³ and draft 3.000 m for the 1,000 t displacement mass.

For inland freshwater at 1,000 kg/m³, the same 1,000 t vessel must displace 1,000.00 m³. Holding Lpp, breadth and hull-form Cb constant gives a hydrostatic draft of **3.075 m**, a 2.5% increase. The hull form and physical appendage hardware remain unchanged; only the equilibrium draft and displacement volume change.

The shallow-water report now calculates the inland and coastal loading conditions separately and selects a separate median Holtrop scenario for each. At H/T=1.2:
- inland freshwater: H=3.690 m, UKC=0.615 m;
- coastal seawater: H=3.600 m, UKC=0.600 m.

Do not use the coastal 3.0 m draft to calculate inland H/T or under-keel clearance for the same displacement mass. This is a static hydrostatic density correction only; squat, dynamic sinkage, trim and density stratification remain unmodelled.


## 13. Conditional speed/power operating cases

The current 1,215-case-per-speed powering sweep supports a provisional operating-speed plan:
- **4.0 m/s (7.78 kn):** economical low-speed sensitivity case; median shaft power about 136 kW.
- **4.5 m/s (8.75 kn):** current conditional nominal MMG case; median shaft power about 220 kW, with the candidate envelope spanning about 157–331 kW.
- **9.2 kn:** comparison against a JICA near-1,000 DWT operating reference; median conditional shaft power about 275 kW.
- **10 kn:** upper speed/power stress case; median conditional shaft power about 411 kW and candidate maximum about 718 kW.

These are conditional single-screw/fixed-pitch model outputs, not measured target performance. The 300–331 kW JICA band is installed engine power on nearby 993–1,046 DWT vessels, not the target shaft-power requirement. The 4.5 m/s case remains the simulation baseline; no engine rating or final operational speed is selected.

Machine-readable decision: `data/reference_vessels/target_cargo_1000t_design_basis/speed_power_design_envelope.yaml`.


## 14. Paired deep-water MMG sensitivity across inland/coastal loading conditions

The conditional single-screw/single-rudder MMG runner now supports both:
- seawater reference loading: 1,025 kg/m³, T=3.000 m;
- freshwater inland loading: 1,000 kg/m³, T=3.075 m at the same 1,000 t displacement mass and constant Cb.

For this environmental comparison, the empirical hull/added-mass prior is regenerated against each loading-condition feature vector. Physical propeller diameter and rudder area are held fixed at their seawater reference hardware dimensions; they are not enlarged merely because the ship floats 2.5% deeper in freshwater. Resistance, nominal propeller operating point, water density and model draft are recalculated for the selected domain.

The CI workflow now generates a separate freshwater conditional MMG sensitivity report alongside the seawater baseline. This adds an inland/coastal loading-condition comparison without claiming shallow-water manoeuvring validation. The current freshwater MMG branch still uses deep-water resistance and does not include squat, bank interaction, current or wind.


## 9. Shallow-water resistance is now included in the conditional MMG surge model

The conditional MMG runner now accepts an optional (H/T) ratio and replaces the deep-water resistance coefficient curve with the published Millward resistance-only increment. The propeller operating point is re-solved to maintain the nominal 4.5 m/s speed, so the output includes the extra shaft RPM and power required under each depth condition.

A paired workflow covers H/T = 19.3, 4.0, 3.0, 2.0, 1.5 and 1.2 using identical empirical-prior draws. This allows the effect of the shallow-water resistance penalty to propagate into the surge force balance and manoeuvring response.

This does not yet correct shallow-water sway/yaw derivatives, added masses, wake/rudder interaction, squat or bank effects. The source's shallow-water validation uses a TPTR pusher-barge; therefore this remains a method-based sensitivity study rather than target-cargo validation.

See `docs/target_shallow_water_mmg_coupling.md` and the workflow `.github/workflows/target-shallow-water-mmg-sweep.yml`.
