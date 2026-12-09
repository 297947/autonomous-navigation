# Public empirical MMG prior data

## Yoshimura S1-S20 public subset

File: `yoshimura_2025_s1_s20_public_subset.csv`

The CSV transcribes the 20 anonymized hydrodynamic cases (S1-S20) reproduced in:

- Guzelbulut, C. (2025), “Identification of Ship Maneuvering Behavior Using Singular Value Decomposition-Based Hydrodynamic Variations,” *Journal of Marine Science and Engineering*, 13(3), 496. DOI: https://doi.org/10.3390/jmse13030496
- The article's Table 1 explicitly says the table is adapted from Yoshimura, Nakamura, Taniguchi and Yasukawa, “Empirical Formulas of Hydrodynamic Parameters for Predicting Ship Maneuvering Based in MMG-Model,” cited as under review at the time. The related final Ocean Engineering paper is: https://doi.org/10.1016/j.oceaneng.2025.121831
- The authors also published an open-access Japanese Society of Naval Architects paper, “Practical Maneuvering Prediction Method from the principal particulars of ship,” *Journal of the Japan Society of Naval Architects and Ocean Engineers*, 41 (2025), 21–33. DOI: https://doi.org/10.2534/jjasnaoe.41.21

The accessible Table 1 is the data source for this CSV. It contains:
- 20 selected anonymized hydrodynamic cases;
- hull-form ratios L/B, B/d and Cb;
- xG/L, Dp/d, AR/(Ld), Dp/H;
- 16 hull-force polynomial coefficients, of which three are published as added-mass-combined terms;
- eight propeller/rudder interaction quantities.

The source article states that the underlying captive-test database contains 32 hydrodynamic behaviours from 30 ship models. The 20 cases used in Table 1 exclude fishing vessels, ferries, trimmed conditions and twin-propeller ships. Do not describe the 20 rows as 20 guaranteed independent vessels.

## Important coefficient-basis warning

The table reports:
- `X_beta_r_minus_m_y` = (X'_{\beta r}-m'_y);
- `X_rr_plus_xG_m_y` = (X'_{rr}+x'_Gm'_y);
- `Y_r_minus_m_x` = (Y'_r-m'_x).

These must not be relabelled as raw (X'_{\beta r}), (X'_{rr}), or (Y'_r). To reconstruct the raw derivatives, independently supply (m'_x), (m'_y), and (x'_G), and use the conversion documented in `src/shipnav/ship_model/mmg_empirical_prior.py`.

The table's ratios and interaction coefficients are empirical priors only. It does not publish the absolute L/B dimensions or full displacement/propeller operating data for each anonymized case.

## Applicability

The source subset is for single-propeller/single-rudder ships. It is a deep-water merchant/full-hull prior and does not provide:
- twin-screw or twin-rudder hydrodynamics;
- inland shallow-water or bank-effect coefficients;
- target-specific propeller curves or rudder actuator limits;
- target-specific PMM/CFD/sea-trial validation.

The target geometry candidate (L/B≈5.379, B/d=3.0, Cb≈0.746) lies inside the public subset's feature ranges. This supports an in-domain geometry-weighted prior, not a claim that the target coefficients have been physically identified.

## Reproduction

Run:

```bash
python scripts/estimate_target_mmg_empirical_prior.py \
  --json-out results/target_cargo_1000t_empirical_mmg_prior.json
```

The estimator uses range-normalized geometry distance, inverse-square neighbour weights, and leave-one-out selection of neighbour count. Its weighted spread is sample dispersion, not a confidence interval.


## Coordinate-sign caveat in the 2025 wrapper article

Guzelbulut (2025) Equation (3), which describes the MMG polynomial basis used with Table 1, prints `beta = asin(v_G/U)`. The cited Yasukawa–Yoshimura MMG standard method defines the ship-fixed axes as x-forward, y-starboard, z-down and drift angle as `beta = atan(-v_m/u)`, i.e. positive beta for port drift. The table itself is adapted from the Yoshimura captive-test database (reference [23] in Guzelbulut), so the current conversion follows the original standard-MMG source basis.

This means the wrapper article's Equation (3) contains a sign/reference-point notation discrepancy relative to the cited standard method (it also writes v_G rather than the standard midship v_m in the beta definition). The current standard-basis-to-project-ENU transform is the working branch, but the discrepancy is retained in the output report and should be confirmed against the original Yoshimura database paper before publication. Do not interpret the table's signs as coordinate-convention-independent.
