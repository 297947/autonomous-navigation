# Motora-chart added-mass prior for the 1,000 t working geometry

**Status:** broad chart-reading prior implemented; not a target-vessel measurement.

## 1. Public source basis

The added-mass module digitizes broad ranges from Seizo Motora's open-access chart papers:

- Motora (1959), Part 1, added moment of inertia about the z axis, *Journal of Zosen Kiokai*, Vol. 105, pp. 83–92, DOI: https://doi.org/10.2534/jjasnaoe1952.1959.83.
- Motora (1960), Part 2, added mass for longitudinal motion, Vol. 106, pp. a59–a62, DOI: https://doi.org/10.2534/jjasnaoe1952.1960.a59.
- Motora (1960), Part 3, added mass for transverse motion, Vol. 106, pp. a63–a68, DOI: https://doi.org/10.2534/jjasnaoe1952.1960.a63.

The original papers report model-test-based relationships of added mass and added yaw inertia to hull form. Part 2 notes that (m_x/m) increases with (C_B) and (L/B); Part 3 reports that (m_y/m) decreases as (C_B) increases and increases for more slender hulls. These are source relationships, not target-specific measurements.

## 2. Current chart-reading brackets

The code uses the following broad readings as provisional central values and intervals:

| Quantity | Central | Range | Source locator |
|---|---:|---:|---|
| (m_x/m) | 0.05 | 0.04–0.06 | Motora Part 2, Fig. 7 |
| (m_y/m) | 0.80 | 0.70–0.90 | Motora Part 3, Fig. 9 |
| (kappa_{z1}/L) | 0.185 | 0.17–0.20 | Motora Part 1, Fig. 13 |

These are manual chart-reading brackets, not statistical confidence intervals. They are deliberately broad. The original charts should be digitized at higher resolution before any publication-quality uncertainty claim.

## 3. Nondimensionalization

The current MMG force scale is (0.5ho L^2dU^2). Therefore the nondimensional rigid-body mass scale is:

[
m' = rac{m}{0.5ho L^2d}
=rac{2Delta}{ho L^2d}
=rac{2
abla}{L^2d}
]

The added-mass coefficients are:

[
m_x' = left(rac{m_x}{m}ight)m',
qquad
m_y' = left(rac{m_y}{m}ight)m'
]

and the added yaw moment of inertia is:

[
J_z'=m'left(rac{kappa_{z1}}{L}ight)^2
]

The rigid-body yaw inertia (I_{zG}') is not supplied by the Motora added-yaw-inertia chart. The current code retains a separate (k_{zz}/L) bracket of 0.24–0.26 (central 0.25), cross-referenced from N7/M1102 published particulars. This is a separate prior and must not be described as a Motora result.

## 4. Current target design result

For the working geometry (L_{pp}=48.41) m, (B=9.0) m, (d=3.0) m, displacement mass (1,000,000) kg and provisional density (1,025) kg/m³:

- displacement volume: 975.61 m³;
- (m'): approximately 0.276;
- (m_x'): approximately 0.0139 (chart bracket approximately 0.0111–0.0167);
- (m_y'): approximately 0.222 (chart bracket approximately 0.194–0.250);
- (J_z'): approximately 0.0095 (chart bracket approximately 0.0080–0.0111);
- (I_{zG}'): separately estimated from the N7/M1102 (k_{zz}/L) bracket.

These values are useful initial-condition priors for parameter sweeps. They are not sufficient to execute or validate the target MMG model.

## 5. Coupling to the Yoshimura effective hull derivatives

The Yoshimura S1-S20 table reports three combined terms. With the added-mass priors, the project package now computes sensitivity ranges for:
- (X'_{eta r});
- (X'_{rr});
- (Y'_r).

It evaluates the eight corners of the (m_x'), (m_y') and (x_G/L) ranges. The current (x_G/L) bracket ([-0.01,0.035]) is an explicit sensitivity assumption because the target loading condition and reference-point sign are not known.

The package preserves all other Yoshimura terms in their source-effective basis. It does not silently convert all 16 coefficients to raw derivatives.

## 6. Run and outputs

```bash
python scripts/build_target_mmg_prior_package.py \
  --json-out results/target_cargo_1000t_mmg_prior_package.json
```

The output is a provisional prior package. It is not copied into `configs/ship_parameters.example.yaml` and does not select a propulsion architecture.

## 7. Remaining closure items

1. Replace manual chart readings with traceable digitization and point-by-point chart coordinates.
2. Obtain target loading-condition (x_G), (I_{zG}), displacement and hydrostatics.
3. Compare Motora values against alternative added-mass methods (strip theory, CFD, captive tests) on the working geometry.
4. Do not treat deep-water added-mass priors as shallow-water values; depth dependence requires a separate model.
