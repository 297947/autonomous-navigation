# Geometry-conditioned empirical MMG prior for the 1,000 t cargo design

**Status:** public-data prior pipeline implemented; target-specific coefficients remain unvalidated.

## 1. Public source and usable data

The data file `data/empirical_priors/yoshimura_2025_s1_s20_public_subset.csv` transcribes Table 1 (S1-S20) from Guzelbulut (2025), which explicitly identifies the table as adapted from Yoshimura, Nakamura, Taniguchi and Yasukawa's 2025 empirical MMG database work.

The source article reports an underlying captive-test database of 32 hydrodynamic behaviours from 30 ship models. Its selected 20 cases exclude fishing vessels, ferries, trimmed conditions and twin-propeller vessels. These 20 anonymized cases are therefore not asserted to be 20 statistically independent ship identities.

Sources:
- Guzelbulut (2025), *JMSE* 13(3), 496, Table 1. https://doi.org/10.3390/jmse13030496
- Yoshimura et al. (2025), *Ocean Engineering* 337, 121831. https://doi.org/10.1016/j.oceaneng.2025.121831
- Yoshimura et al. (2025), *Practical Maneuvering Prediction Method from the principal particulars of ship*, J-JASNAOE 41, 21–33. https://doi.org/10.2534/jjasnaoe.41.21

## 2. Target geometry features

The prior uses three nondimensional hull-form features:
- (L/B);
- (B/d);
- (C_B).

For the provisional working geometry (Lpp=48.41 m, B=9.0 m, d=3.0 m, Cb=0.7464), the target feature vector is approximately:

[
[L/B, B/d, C_B]=[5.379, 3.000, 0.7464]
]

All three features lie inside the public S1-S20 feature bounds. The estimate is therefore an in-domain interpolation in this three-feature space, not a geometric extrapolation.

## 3. Estimator

The estimator uses range-normalized Euclidean distance across the three source features:

[
d_i=sqrt{\frac{1}{3}sum_j
left(\frac{x_j-x_{ij}}{x_{j,max}-x_{j,min}}ight)^2}
]

It selects the neighbour count (k) by pooled leave-one-out normalized RMSE across the 16 published effective hull-force coefficients. The (k) nearest cases are combined using inverse-square distance weights:

[
w_i=\frac{d_i^{-2}}{sum_{jin N_k}d_j^{-2}}
]

For each coefficient, the output contains a weighted mean, weighted sample spread, and neighbour minimum/maximum. These are empirical dispersion measures, not confidence intervals.

## 4. Critical coefficient-basis warning

The source table does not publish all coefficients as raw derivatives. It publishes three added-mass-combined quantities:

| Published field | Meaning |
|---|---|
| `X_beta_r_minus_m_y` | (X'_{\beta r}-m'_y) |
| `X_rr_plus_xG_m_y` | (X'_{rr}+x'_Gm'_y) |
| `Y_r_minus_m_x` | (Y'_r-m'_x) |

The prior preserves these exact combined names. It does not mislabel them as (X'_{\beta r}), (X'_{rr}), or (Y'_r).

If the target's added-mass coefficients and (x_G/L) are independently established in the same nondimensionalization, the raw beta-basis coefficients can be reconstructed:

[
X'_{\beta r}=(X'_{\beta r}-m'_y)+m'_y
]

[
X'_{rr}=(X'_{rr}+x'_Gm'_y)-x'_Gm'_y
]

[
Y'_r=(Y'_r-m'_x)+m'_x
]

The conversion helper in `mmg_empirical_prior.py` implements these equations. Do not estimate (m'_x), (m'_y), or (x'_G) from the same combined coefficients without a separate model.

## 5. Applicability limits

The public cases support a deep-water, single-propeller/single-rudder empirical prior only. The prior does not:
- establish the target vessel's propulsion architecture;
- provide twin-screw or twin-rudder coefficients;
- include shallow-water, bank, current or wind corrections;
- provide absolute propeller/rudder dimensions or operating curves;
- constitute PMM/CFD/sea-trial identification of the target.

The output is stored separately from `configs/ship_parameters.example.yaml`. It must not be used as an executable target parameter file without mass-property closure, propulsion/rudder data and independent maneuvering validation.

## 6. Run and test

```bash
python scripts/estimate_target_mmg_empirical_prior.py \
  --json-out results/target_cargo_1000t_empirical_mmg_prior.json
```

The workflow tests CSV transcription, in-domain feature coverage, combined-term preservation, raw-term reconstruction when added masses are supplied, and explicit out-of-domain marking.


## 7. Source-to-project ENU sign conversion

The source MMG convention uses x-forward, y-starboard-positive and positive clockwise yaw. The project uses x-forward, y-port-positive and positive counter-clockwise yaw. Standard MMG drift angle \(\beta=-v_{starboard}/U\) is unchanged by this conversion because it equals \(v_{port}/U\). Yaw rate, lateral force and yaw moment change sign together.

The estimator therefore reports both:
- `source_effective_hull_coefficients`: transcribed weighted means in the published table basis;
- `project_enu_effective_hull_coefficients`: the same effective coefficients after the exact sign transformation.

The transformed terms are:
- negate the source value of `X_beta_r_minus_m_y` and rename the ENU effective term `X_beta_r_plus_m_y` because r changes sign while surge force does not;
- negate `Y_beta`, `Y_beta3`, and `Y_beta_r2` because lateral force changes sign and those terms have even powers of r;
- negate `N_beta`, `N_beta3`, and `N_beta_r2` because yaw moment changes sign and those terms have even powers of r;
- retain the other effective coefficients.

The conversion is implemented and unit-tested in `transform_yoshimura_effective_coefficients_to_project_enu`. Do not flip beta independently of yaw rate and the lateral-force/yaw-moment channels.


## 8. Correct order for recovering raw derivatives and converting axes

The combined table terms must be decomposed in the original Yoshimura basis first. With source-basis (m'_x,m'_y,x'_G):

[
X'_{\beta r,s}=(X'_{\beta r,s}-m'_y)+m'_y
]
[
X'_{rr,s}=(X'_{rr,s}+x'_Gm'_y)-x'_Gm'_y
]
[
Y'_{r,s}=(Y'_{r,s}-m'_x)+m'_x
]

Then convert raw derivatives from source starboard/clockwise axes to project port/counter-clockwise axes:
- (X'_{\beta r,p}=-X'_{\beta r,s});
- (X'_{rr,p}=X'_{rr,s});
- (Y'_{r,p}=Y'_{r,s}).

The combined (X'_{\beta r}-m'_y) term itself changes sign under the coordinate conversion, but it must **not** be used with the source-basis reconstruction formula after that sign change. The combined target package therefore reconstructs in source basis first and transforms the recovered raw derivative second. A regression test checks this exact order.


The ENU report therefore renames the transformed combined surge coupling to `X_beta_r_plus_m_y`. It is not correct to keep the source label `X_beta_r_minus_m_y` after transforming its sign. Algebraically:

[
E_s=X'_{\beta r,s}-m'_y,qquad
E_p=-E_s=X'_{\beta r,p}+m'_y
]

The raw project coefficient is (X'_{\beta r,p}=-(E_s+m'_y)). The implementation follows this sequence in the combined target package and preserves both source and project effective mappings with distinct names.


**Source sign caveat:** the Guzelbulut (2025) wrapper article's Equation (3) prints `beta=asin(v_G/U)`, whereas the cited Yasukawa–Yoshimura standard MMG method defines the source axes as x-forward/y-starboard/z-down and `beta=atan(-v_m/u)). The Table 1 data are adapted from the Yoshimura captive-test database, so the current transform follows that original standard basis. The wrapper article also uses (v_G) where the standard midship-based definition uses (v_m). This notation/sign discrepancy is retained as an author-confirmation item; the prior output marks the standard-basis transform as inferred rather than independently verified.


## 8. Joint prior ensemble for robustness and parameter-sensitivity studies

A reproducible scenario generator is now available in `src/shipnav/ship_model/mmg_prior_ensemble.py` and `scripts/build_target_mmg_prior_ensemble.py`.

Rather than perturbing all hull derivatives independently, each draw first selects one complete S1-S20 neighbour row using the geometry-conditioned inverse-distance weights. This preserves the within-case correlation among hull derivatives and rudder/propeller interaction parameters. Each draw then samples:
- (m_x/m), (m_y/m) and the added yaw radius from the Motora chart-reading brackets;
- (k_{zz}/L) from the separate N7/M1102 cross-reference bracket;
- (x_G/L) from the declared engineering sensitivity interval;
- (D_p/d) from the selected empirical case, as a propeller-size prior only.

The generator reconstructs the three added-mass-combined derivatives in the original source basis, then transforms raw derivatives into project ENU. It outputs dimensional (m_x), (m_y), (J_z), (I_{zG}), (x_G), and a conditional (D_p) prior.

Run:

```bash
python scripts/build_target_mmg_prior_ensemble.py \
  --sample-count 1000 --seed 20261209 \
  --json-out results/target_cargo_1000t_mmg_prior_ensemble_summary.json \
  --samples-csv-out results/target_cargo_1000t_mmg_prior_ensemble_samples.csv
```

The JSON contains source-neighbour weights and ensemble quantiles; the CSV contains each draw and nested coefficient groups. The ensemble is a reproducible engineering sensitivity design, not a Bayesian posterior or calibrated confidence interval. It is conditional on single-propeller/single-rudder deep-water data. The propeller diameter ratio is not a selected propeller specification, and rudder area remains unavailable because the table's (A_R/(Ld)) scale convention has not been confirmed.

This ensemble provides the next input for target-model Monte Carlo robustness once a resistance law, propeller curve, rudder geometry and actuator limits have been selected or sourced.
