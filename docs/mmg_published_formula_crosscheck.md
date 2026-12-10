# Published Yoshimura formula cross-check for the 1,000 t cargo design

**Status:** published formula implementation and kNN comparison are in the codebase. This is a source/model-form consistency check, not independent external validation or target-vessel identification.

## 1. Why this is the next parameter-estimation step

The target geometry now has two parameter-estimation representations:

1. a geometry-weighted k-nearest-neighbour prior from the public S1-S20 subset;
2. direct published regression formulas from Yoshimura et al. (2025).

The two methods are related to the Yoshimura captive-test database. Their agreement is useful for detecting transcription, basis and model-form differences, but must not be described as validation against an independent dataset.

The 2011 Yoshimura-Masumoto paper is retained as a historical interaction-coefficient baseline, not as the primary formula set for the 1,000 t target.

## 2. 2025 even-keel linear derivatives

For an even-keel merchant vessel, the implementation uses:

[
k=\frac{2d}{L_{pp}},\qquad q=\frac{C_b}{L_{pp}/B}=\frac{C_bB}{L_{pp}}
]

[
Y'_{\beta,0}=0.5\pi k+1.3q
]

[
(Y'_r-m'_x)_0=0.38q
]

[
N'_{\beta,0}=1.05k
]

[
N'_{r,0}=-0.56k+k^2
]

The source coefficients are transformed into project ENU axes together: beta remains positive for port drift, while the lateral-force and yaw-moment signs change. Thus (Y'_{\beta}) and (N'_{\beta}) change sign; ((Y'_r-m'_x)) and (N'_r) retain their signs.

The 2025 trim corrections are not enabled in the implementation. Non-zero trim is rejected rather than approximated. The present target design point is explicitly even keel.

## 3. 2025 rudder/hull/propeller interaction formulas

For the merchant-ship branch:

[
1-t_R=0.503+1.93q
]

[
a_H=3.10q,qquad x'_H=-0.416,qquad k_x=0.555
]

The rudder wake relation is:

[
\epsilon=\frac{0.426}{1-w_P}+0.397
]

[
1-w_R=0.426+0.397(1-w_P)
]

The code calculates (epsilon) and (1-w_R) only when (1-w_P) is explicitly supplied. It does not silently invent a propeller wake value.

## 4. Historical 2011 interaction comparison

Yoshimura and Masumoto (2011) provide an earlier interaction regression:
- (1-t_R=0.61+0.32\tau');
- (a_H=2.10q) for merchant ships;
- (x'_H=-0.4);
- (k_x=0.55);
- (gamma_R=2.06q+0.14);
- (l'_R=-0.9).

These are kept in a separate legacy field. The 2011 and 2025 regressions are not blended.

## 5. Numerical cross-check at the current working geometry

Input:
- Lpp = 48.41 m;
- B = 9.0 m;
- d = 3.0 m;
- Cb = 0.7464097;
- even keel;
- merchant-ship branch.

Derived (k=0.1239413), (q=0.1387665).

| Parameter | 2025 formula, project basis | S1-S20 kNN prior | Relative difference |
|---|---:|---:|---:|
| (Y'_{\beta}) | -0.37508 | -0.30669 | -22.30% |
| (Y'_r-m'_x) | 0.05273 | 0.05039 | +4.65% |
| (N'_{\beta}) | -0.13014 | -0.13073 | +0.45% |
| (N'_r) | -0.05405 | -0.05054 | -6.93% |
| (1-t_R) | 0.77082 | 0.80848 | -4.66% |
| (a_H) | 0.43018 | 0.39458 | +9.02% |
| (x'_H) | -0.41600 | -0.43273 | +3.87% |
| (k_x) | 0.55500 | 0.53175 | +4.37% |

The strongest agreement is in (N'_{\beta}), (Y'_r-m'_x), and the interaction coefficients. (Y'_{\beta}) is the main disagreement and should receive priority in uncertainty/sensitivity studies. The formula point estimate and kNN weighted mean remain separate; they are not averaged.

## 6. Implied propeller wake prior

The 20-case S1-S20 prior gives a weighted epsilon mean of approximately 1.1612. Inverting the 2025 merchant relation gives:

[
1-w_P=\frac{0.426}{\epsilon-0.397}\approx0.5575
]

[
w_{P0}\approx0.4425,qquad 1-w_R\approx0.6473
]

The joint prior ensemble now calculates these values per source-case draw and reports their distribution. This is an **implied empirical wake prior**, not a directly measured target-vessel wake fraction.

It provides a usable initial range for the generic single-screw wake-law sensitivity study, but does not identify the wake-versus-drift coefficients (C_1/C_2), the propeller open-water curve, propeller pitch, shaft rpm or thrust deduction.

## 7. Reproduction

```bash
python scripts/compare_yoshimura_formula_vs_knn.py \
  --json-out results/target_cargo_1000t_yoshimura_formula_comparison.json

python scripts/build_target_mmg_prior_ensemble.py \
  --sample-count 1000 --seed 20261209 \
  --json-out results/target_cargo_1000t_mmg_prior_ensemble_summary.json
```

Implementation:
- `src/shipnav/ship_model/mmg_yoshimura_regression.py`
- `scripts/compare_yoshimura_formula_vs_knn.py`
- `src/shipnav/ship_model/mmg_prior_ensemble.py`

## 8. What remains before a target MMG simulation is physically meaningful

The hull and mass priors now have a repeatable initial range, and a merchant-ship propeller wake prior can be derived. Still missing for an executable target configuration:
- confirmed propulsion/rudder architecture;
- target or justified prior propeller (K_T(J),K_Q(J)) curve and pitch;
- thrust deduction (t_P);
- target rudder geometry and actuator limits;
- resistance curve for the target loading condition;
- confirmation of (x_G), added mass and yaw inertia ranges;
- target-specific free-running or captive-test validation.

Do not populate `configs/ship_parameters.example.yaml` from this report alone.
