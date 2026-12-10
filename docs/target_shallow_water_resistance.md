# Conditional shallow-water resistance layer for the 1,000 t cargo design

**Status:** implemented as a resistance-only sensitivity layer. It is not a complete shallow-water MMG model and is not target-vessel physical validation.

## 1. Source and equation

Zhang et al. (2025), *Towards autonomous inland shipping: a manoeuvring model in confined waterways*, *Ships and Offshore Structures*, 20(6), 767–779, DOI 10.1080/17445302.2024.2358284, reproduce the Millward (1989) additional viscous form-factor correction:

[
D_k=0.644(H/T)^{-1.72}
]

Their resistance expression adds (D_k) to the deep-water viscous form factor. For the project's Holtrop-Mennen resistance result, the corresponding incremental term is implemented as:

[
Delta R=R_FD_k
]

[
R_{mathrm{shallow}}=R_{mathrm{deep}}+Delta R
]

where (R_F) is the ITTC-1957 frictional resistance returned by the deep-water Holtrop calculation. The correction is added to the hull friction term only; the remaining deep-water resistance components are retained.

The source paper validates its inland pusher-barge model at H/T=19.3, 1.5 and 1.2. The code restricts the correction to the published interval 1.2–19.3 rather than extrapolating beyond it.

Source:
- Zhang et al. (2025), DOI: https://doi.org/10.1080/17445302.2024.2358284
- Millward (1989), as cited for the Dk correction in Zhang et al., Eq. (6).

## 2. Target design scenarios

For the provisional target draft of 3.0 m, the H/T scenarios correspond to:

| H/T | Water depth H | Under-keel clearance H-T | Interpretation |
|---:|---:|---:|---|
| 19.3 | 57.9 m | 54.9 m | Deep-water reference |
| 4.0 | 12.0 m | 9.0 m | Weak confinement reference |
| 3.0 | 9.0 m | 6.0 m | Shallow-water onset screen |
| 2.0 | 6.0 m | 3.0 m | Shallow |
| 1.5 | 4.5 m | 1.5 m | Medium-shallow |
| 1.2 | 3.6 m | 0.6 m | Very shallow / low UKC case |

The report evaluates two density assumptions separately:
- freshwater inland: 1,000 kg/m³;
- seawater coastal: 1,025 kg/m³.

Both densities are provisional environmental assumptions. The resistance hull-form scenario is the same median deep-water Holtrop-Mennen case used by the conditional single-screw MMG model.

## 3. Implementation

- `src/shipnav/ship_model/mmg_shallow_water.py`
  - computes (D_k);
  - adds (Delta R=R_FD_k);
  - returns corrected resistance, effective power and MMG (R'_0);
  - builds separate (R'_0(U)) curves for each H/T.
- `scripts/build_target_shallow_water_resistance_envelope.py`
  - selects the same median deep-water Holtrop scenario used by the conditional MMG runner;
  - generates inland and coastal density branches;
  - writes a machine-readable report.
- `tests/test_mmg_shallow_water.py` and `tests/test_target_shallow_water_resistance_envelope.py`
  - verify the equation, monotonic depth trend, MMG curve validity and published H/T bounds.

Run:

```bash
python scripts/build_target_shallow_water_resistance_envelope.py \
  --json-out results/target_cargo_1000t_shallow_water_resistance_envelope.json
```

## 4. What is deliberately not corrected yet

This implementation changes only the resistance curve. It does not alter:
- hull manoeuvring derivatives (X'_{ij},Y'_{ij},N'_{ij});
- added masses or yaw inertia;
- propeller wake, thrust deduction or open-water coefficients;
- rudder inflow, normal-force coefficients or steering interaction;
- dynamic sinkage, trim, squat feedback or under-keel-clearance variation;
- bank-induced forces and moments;
- river-current effects.

The source Zhang et al. model is based on a twin-propeller/twin-rudder pusher-barge convoy, with captive and free-running validation for that system. Its pusher-barge hydrodynamic coefficients are not transferred to the project's single-screw cargo candidate.

## 5. Next shallow-water work package

1. Treat the present (D_k) resistance term as a first-order resistance sensitivity only.
2. Add a separate depth-dependent hull-derivative layer only when supported by published captive-test data or a validated method.
3. Add rudder and propeller shallow-water corrections as separate modules.
4. Add squat/sinkage/trim as a coupled speed- and depth-dependent state correction, not as a static resistance coefficient.
5. Add bank effects only after channel geometry and a source-compatible bank-force model are available.
6. Validate against a target-like single-screw cargo model or independent trials before claiming inland-waterway physical validity.


## 6.1 Hydrostatic density correction for inland versus coastal loading

A consistency issue was identified and corrected in the density comparison. The target is specified by a fixed displacement **mass** of 1,000 t. Holding both the 3.0 m seawater draft and 975.61 m³ displacement volume unchanged while changing density to 1,000 kg/m³ would no longer represent the same 1,000 t vessel.

The revised builder therefore holds the hull form and displacement mass constant and recalculates displacement volume and equilibrium draft for each density:

[

abla=\frac{m}{\rho},\qquad
T=\frac{\nabla}{L_{pp}B C_B}
]

For the current design point:
- coastal seawater (1,025 kg/m³): displacement volume 975.61 m³, draft 3.000 m;
- inland freshwater (1,000 kg/m³): displacement volume 1,000.00 m³, draft 3.075 m;
- (L_{pp}), (B), and (C_B) are held constant.

The freshwater draft is 2.5% greater. The builder now reselects the median Holtrop resistance scenario separately for each density-adjusted loading condition and calculates water depth from the actual domain draft. At H/T=1.2, this gives H=3.69 m in freshwater and H=3.60 m in seawater. Under-keel clearance is 0.615 m and 0.600 m respectively.

This is a hydrostatic first-order adjustment under constant hull-form coefficients. It does not model dynamic sinkage, trim, squat or density stratification.
