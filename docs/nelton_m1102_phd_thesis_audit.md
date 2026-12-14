# Nelton M1102 expanded public MMG dataset: PhD thesis audit

**Audit date:** 2026-12-09  
**Primary source:** Radosław Kołodziej, Gdańsk University of Technology, PhD thesis (2024).  
**English title:** *Prediction of maneuvering performance of single propeller ships of any type of geometry at an early design stage with the use of numerical methods.*  
**Status:** substantially complete public parameter set for a model-scale CFD-based MMG benchmark; one resistance-sign ambiguity remains.  
**Research role:** independent cargo-ship reference benchmark, not the approximately 1,000 t displacement thesis target.

## 1. Why this changes the data-acquisition decision

The thesis is a companion primary source to Kołodziej & Hoffmann (2024), not merely another paper repeating the same tables. It identifies the cargo vessel as model **M1102** and contains:

- model particulars, including underwater displacement volume;
- the propeller model CP401 and its open-water (K_T(J)) and (K_Q(J)) polynomial coefficients;
- propeller and rudder longitudinal positions;
- PMM and numerical captive-test force tables;
- hull derivatives;
- model-test and CFD propeller/rudder interaction studies;
- the final CFD-derived manoeuvring parameter set in Table 35;
- 35-degree turning-circle and 10/10, 20/20 zig-zag comparisons against independent free-running model tests in Table 36.

The author explicitly grants free use of the thesis for scientific or didactic purposes in the opening declaration. This is not a blanket CC BY licence for unrestricted republication of the thesis; cite the thesis and do not redistribute its complete PDF or figures as project-owned material.

**Decision:** no application to obtain the published M1102 parameter tables or propeller curve is required. A narrow author query may still be needed for the resistance-sign convention, original Simulink source and raw free-running time histories.

## 2. Identity and physical scale

The thesis identifies M1102 as a Nelton-designed cargo ship. It is a single-screw vessel with:
- one four-bladed, left-handed, controllable-pitch propeller;
- CP401 propeller model, (P/D_{0.7}=0.960);
- one conventional NACA 0020 rudder;
- model scale 1:25;
- full-scale design speed 16 kn;
- approximate full-scale length 155 m.

| Particular | Model scale |
|---|---:|
| Lpp | 6.217 m |
| Waterline breadth | 1.064 m |
| Fore/aft draft | 0.324 m |
| Underwater displacement volume | 1.362 m³ |
| Block coefficient | 0.636 |
| xG from midship | -0.057 m |
| kzz/Lpp | 0.25 |
| Propeller diameter | 0.233 m |
| Rudder projected area | 0.0414 m² |
| Rudder height | 0.23 m |
| xR/Lpp | -0.5 |
| xP/Lpp | -0.491 |

These are model-scale data. The thesis does not establish M1102 as a 1,000 t displacement vessel. Its role is method and model-validation reference only.

## 3. Nondimensional rigid-body mass and inertia

The thesis defines mass and yaw-inertia normalizations:

`m' = m/(0.5 rho Lpp^2 T_M)`

`I'_{zG} = I_{zG}/(0.5 rho Lpp^4 T_M)`

Since the model mass is `m = rho * displacement_volume`, water density cancels:

`m' = 2 * displacement_volume/(Lpp^2 * T_M)`

With `displacement_volume = 1.362 m^3`, `Lpp = 6.217 m`, `T_M = 0.324 m`, and `kzz/Lpp = 0.25`:

| Derived quantity | Value |
|---|---:|
| Nondimensional rigid-body mass m' | 0.2175205829 |
| Nondimensional yaw inertia I'zG | 0.0135950364 |
| Nondimensional xG/Lpp | -0.0091684092 |

These are derived values, not directly measured mass/inertia. A fully nondimensional simulation does not need the tank-water density. Do not claim a dimensional model mass without a sourced water density.

## 4. Propeller open-water characteristics are public

Appendix 1, Figure 110, identifies:
- test number 22048;
- propeller model CP401;
- diameter 0.2331 m;
- four-bladed left-handed CPP;
- pitch ratio (P/D_{0.7}=0.960);
- open-water test rotation rate 12.00 rps.

The figure includes a fourth-order polynomial coefficient table. With (J) as advance coefficient:

`K_T(J) = sum_{i=0}^4 NKT_i * J^i`

`K_Q(J) = sum_{i=0}^4 NKQ_i * J^i`

| i | NKT_i | NKQ_i |
|---:|---:|---:|
| 0 | 0.40274 | 0.05797 |
| 1 | -0.32945 | -0.04782 |
| 2 | -0.18264 | -0.00262 |
| 3 | 0.21775 | 0.00280 |
| 4 | -0.10393 | -0.00424 |

These coefficients are transcribed from the thesis's published Appendix 1 polynomial table. They are not guessed from a generic propeller or digitized from a curve. The operating propeller rate used for the M1102 manoeuvring model is 9.3 rps, not the 12 rps used for the open-water test.

## 5. Published CFD-based manoeuvring parameter set

Table 35 gives the parameter set used for the thesis's numerical manoeuvring prediction. Keep it separate from the PMM-derived parameter set in Table 23 and from the earlier journal article's Tables 3–4.

### 5.1 Hull derivatives

| Derivative | Table 35 |
|---|---:|
| X'ββ | -0.0053 |
| X'ββββ | 0.7777 |
| X'βr | -0.0820 |
| X'rr | -0.0108 |
| Y'β | 0.1804 |
| Y'βββ | 0.7960 |
| Y'ββr | -0.0504 |
| Y'βrr | 0.2107 |
| Y'r | 0.0517 |
| Y'rrr | 0.0133 |
| N'β | 0.0688 |
| N'βββ | -0.2023 |
| N'ββr | -0.1367 |
| N'βrr | -0.0342 |
| N'r | -0.0233 |
| N'rrr | -0.0115 |

Added-mass coefficients:
- m'x = 0.0187;
- m'y = 0.1443;
- J'z = 0.0048.

The derivatives are fitted in the thesis's `beta` / `r'` basis. Do not copy them blindly into a backend using a different lateral-velocity basis.

### 5.2 Propeller, rudder and interaction parameters

| Parameter | Table 35 / supporting tables |
|---|---:|
| xP/Lpp | -0.491 |
| tP | 0.211 |
| wP0 | 0.279 |
| tR | 0.3340 |
| aH | 0.2933 |
| xH/Lpp | -0.4140 |
| xR/Lpp | -0.5000 |
| epsilon | 1.1510 |
| kappa | 0.4778 |
| gammaR+ (corrected) | 0.3160 |
| gammaR- (corrected) | 0.4120 |
| lR/Lpp | -0.5500 |
| eta | approximately 1.0 |

The rudder lift-gradient factor can be derived from the reported area and height using the thesis equation:

`Lambda = hR^2/AR`

`f_alpha = 6.13 Lambda/(2.25+Lambda) ≈ 2.220315`

The manoeuvring operating condition is model-scale speed 1.646 m/s, propeller rate 9.3 rps and rudder rate 2.32 deg/s. The thesis uses a fixed-step fourth-order Runge–Kutta solver with dt = 0.01 s.

## 6. PMM/CMT measurements and free-running validation

The thesis provides more than a final coefficient table:
- Table 17: PMM model tests with multiple rudder angles and measured forces/moments;
- Table 18: corresponding numerical rudder-force tests;
- Table 19: drift towing results comparing model tests and numerical results;
- Table 20: numerical rotating-arm results;
- Tables 21–23: propeller-load tests and interaction coefficients;
- Table 34: corrected flow-straightening factors;
- Table 35: final manoeuvring simulation parameter set.

The free-running tests were performed on Lake Isąg. The thesis reports:
- water depth about ten times model draft;
- maximum wind speed 2 m/s;
- 10 Hz data acquisition;
- position accuracy ±0.2 m;
- heading and yaw-rate measurement accuracy ±2.5%.

Table 36 compares free-running model-test results with numerical predictions for:
- 35-degree starboard and port turning circles;
- 10/10 zig-zag;
- 20/20 zig-zag.

This is substantially stronger than the 2024 journal article alone. The thesis includes independent free-running model tests, whereas the journal paper's Table 5 indices are simulation predictions using different coefficient-acquisition sets.

The thesis does not provide a separate downloadable raw CSV/NMEA package in the public PDF. It provides summary indices and plotted time histories.

## 7. Important source-version differences

Do not combine values from these distinct sources/sets:

| Parameter | 2024 journal article Table 4 | PhD thesis Table 35 |
|---|---:|---:|
| tP | 0.255 | 0.211 |
| wP0 | 0.367 | 0.279 |
| xP/Lpp | not reported | -0.491 |
| kappa / kx | kx=0.55 | kappa=0.4778 |
| lR/Lpp | model-test set missing; numerical set -0.82 | CFD simulation set -0.55 |
| gammaR+ | 2024 article model/numerical values | corrected 0.3160 |
| gammaR- | 2024 article model/numerical values | corrected 0.4120 |

The thesis Table 35 values are the parameter set to use when attempting to reproduce the thesis's Table 36 numerical results. They are not a silent update of the journal paper's model-test parameter set.

## 8. Resistance sign convention remains an explicit blocker

The thesis reports:
- Table 1 physical model resistance: R0 = +40.7 N (positive resistance magnitude);
- Table 35: R0' = -0.0149;
- the printed hull-force equation uses a term `-R0'`.

If Table 35's negative value is inserted literally into the equation with a leading minus, the zero-drift hull force becomes positive, contrary to the measured positive resistance magnitude. Two internally consistent representations are possible:

1. use positive resistance magnitude (R0'=+0.0149) and the equation term (-R0');
2. use signed force coefficient (R0'=-0.0149) and add it directly to the hull-force polynomial.

Do not silently use the negative table value with the printed minus sign. The implementation should retain two explicit sign branches and compare each with the free-running Table 36 results. The branch that matches the physical drag sign and reproduces the published manoeuvring indices is the candidate implementation; author confirmation remains preferable before claiming exact source reproduction.

## 9. Recommended implementation sequence

1. Build a standalone M1102 dimensionless MMG implementation from the thesis equations, not by copying coefficients into the stock ShipMMG adapter.
2. Implement the CP401 (K_T(J)) and (K_Q(J)) polynomials and the thesis-specific wake/rudder-inflow equations.
3. Preserve the thesis's native North-East / starboard-positive / clockwise convention internally, then transform explicitly to the project's ENU / port-positive / counter-clockwise convention.
4. Run both explicit R0 sign branches.
5. Reproduce 35-degree turning-circle indices and 10/10 and 20/20 zig-zag indices; compare against Table 36.
6. Perform timestep refinement around dt=0.01 s and report numerical sensitivity separately from model-to-experiment error.
7. Only after this benchmark is stable should the implementation be considered for integration with route planning. It remains a deep-water cargo-ship model-scale reference, not the target-vessel model.

## 10. Source and research boundary

Primary source:
https://cdn.files.pg.edu.pl/main/BIP/Doktoraty/Rady%20dyscyplin%20naukowych/In%C5%BCynieria%20mechaniczna/Rados%C5%82aw%20Ko%C5%82odziej/Rozprawa%20doktorska.pdf

The thesis's scope is calm-water manoeuvring in deep/unrestricted water. It does not validate shallow-water inland operation, current, wind, bank effects, squat, dynamic under-keel clearance or the approximately 1,000 t displacement thesis target.

**Conclusion:** the previously missing CP401 open-water curve, propeller position, displacement volume, full CFD interaction set and independent free-running model-test comparisons are now publicly available. A broad data request to the authors is no longer justified. The next technical task is a source-faithful M1102 reproduction with explicit resistance-sign handling.


## 11. Additional equation-sign ambiguity found during first numerical reproduction

The first standalone 35-degree turning simulation using the literal `v_m' = sin(beta)` interpretation becomes dynamically unstable: lateral velocity and yaw rate grow until the integration diverges. This is not an ordinary solver-timestep issue.

A source reinspection identifies an internal ambiguity:
- Figure 13 depicts positive `beta` in the direction opposite to positive starboard sway in the thesis's local axes.
- The text immediately following Equation 32 states `v_m' = sin(beta)`.
- The hull derivatives in Table 35 are labelled by `beta`, while the equations of motion use the midship lateral velocity `v_m`.

Under the stated starboard-positive native lateral axis, the figure implies `v_m' = -sin(beta)`, opposite to the text's literal relation. The code now retains both interpretations explicitly:
- `printed_eq32`: `v_m' = sin(beta)`;
- `figure13_consistent`: `v_m' = -sin(beta)`.

The hull derivatives are evaluated in their beta basis; they are no longer copied directly as if they were backend v-prime derivatives. Neither branch is certified as the author's implementation until it is compared with Table 36 and, if needed, confirmed by the author.

## 12. Rudder command schedule ambiguity

Table 1 reports a model-scale rudder rate of 2.32 deg/s. Section 6.3 specifies the RK4 integrator and 0.01 s step but does not explicitly state whether the rudder command in the mathematical manoeuvring prediction is rate-limited. The published yaw-rate graph rises rapidly to its peak within roughly the first several seconds, which makes an ideal step input worth testing alongside a 2.32 deg/s rate-limited actuator.

The benchmark runner therefore evaluates both:
- `ideal_step`;
- `rate_limited` using the reported 2.32 deg/s.

This is a reproduction branch, not an assertion that the thesis used either one.

The runner now evaluates the cross-product of:
- two drift-angle interpretations;
- two R0 sign interpretations;
- two rudder-command modes.

It reports turning-circle and zig-zag comparisons against the Table 36 numerical columns. A branch that completes integration is not automatically validated; its manoeuvring-index errors must also be reviewed.


## 13. Numerical reproduction result: one branch now matches Table 36 closely

The expanded branch audit has tested the cross-product of:
- drift-angle interpretation: literal Equation 32 versus Figure 13 coordinate-consistent;
- resistance sign: physical drag versus literal printed equation;
- rudder input: ideal step, 2.32 deg/s, and 11.6 deg/s.

The best-performing source-consistent candidate is:

- drift angle: `figure13_consistent` (`v_m'=-sin(beta)`);
- resistance: `physical_drag` (negative zero-drift hull resistance);
- rudder rate: 11.6 deg/s, the value stated in the Section 6.3 manoeuvring-prediction paragraph.

### 13.1 Turning-circle comparison

| Metric | Table 36 starboard numerical | Reproduction | Relative error |
|---|---:|---:|---:|
| Advance/Lpp | 2.71 | 2.708 | -0.1% |
| Tactical diameter/Lpp | 2.61 | 2.585 | -1.0% |
| Maximum yaw rate | 9.20 deg/s | 9.190 deg/s | -0.1% |
| Steady yaw rate | 4.66 deg/s | 4.635 deg/s | -0.5% |
| Steady speed/U0 | 0.31 | 0.305 | -1.6% |
| Steady diameter/Lpp | 2.06 | 1.993 | -3.2% |

The port-turn results are similarly close:
- advance/Lpp: 2.753 versus 2.76;
- tactical diameter/Lpp: 2.665 versus 2.69;
- maximum yaw rate: 8.969 versus 8.95 deg/s;
- steady yaw rate: 4.577 versus 4.60 deg/s;
- steady speed/U0: 0.313 versus 0.32;
- steady diameter/Lpp: 2.076 versus 2.14.

### 13.2 Zig-zag comparison and OSA definition

The Table 36 OSA values are overshoot **beyond the commanded heading**, not the absolute peak heading. The runner now calculates:

`OSA = |psi_peak| - |psi_command|`

With the same candidate branch and 11.6 deg/s rudder rate:

| Manoeuvre | Metric | Table 36 | Reproduction |
|---|---|---:|---:|
| 10/10 starboard-first | t'A | 1.34 | 1.340 |
|  | 1 OSA | 13.8 deg | 13.89 deg |
|  | 2 OSA | 17.3 deg | 17.50 deg |
| 10/10 port-first | t'A | 1.37 | 1.366 |
|  | 1 OSA | 11.7 deg | 11.71 deg |
|  | 2 OSA | 20.7 deg | 20.92 deg |
| 20/20 starboard-first | t'A | 1.50 | 1.496 |
|  | 1 OSA | 23.5 deg | 23.64 deg |
|  | 2 OSA | 14.4 deg | 14.48 deg |
| 20/20 port-first | t'A | 1.53 | 1.522 |
|  | 1 OSA | 21.6 deg | 21.65 deg |
|  | 2 OSA | 15.7 deg | 15.89 deg |

This is a close reproduction of all four Table 36 zig-zag cases, not merely a qualitative match.

### 13.3 What is and is not resolved

The numerical evidence strongly supports the Figure 13 coordinate-consistent drift-angle branch, physical resistance sign, and 11.6 deg/s rudder rate for reproducing the thesis's Table 36 simulation.

However:
- the thesis text following Equation 32 still conflicts with the sign implied by Figure 13;
- Table 1 distinguishes 11.6 deg/s full-scale and 2.32 deg/s model-scale, while Section 6.3 reports 11.6 deg/s with the model propeller rate;
- the original Simulink implementation is not publicly included.

Therefore the current result should be described as a **close independent reproduction of the published M1102 Table 35/36 benchmark under explicitly stated interpretations**, not a bit-for-bit replication of the author's Simulink model.

The exact best-branch JSON report is generated by:
`python scripts/run_nelton_m1102_reference_validation.py --json-out results/nelton_m1102_reference_validation.json`

The report evaluates all 12 convention/rudder branches and retains the losing branches for auditability.


The dedicated GitHub Actions workflow now enforces this result rather than merely generating a report: the six manoeuvres in the best candidate branch must complete and every compared Table 36 metric must remain within 3.5% relative error. The recorded best branch has a maximum absolute error of 3.234%. The full 12-branch comparison summary is committed at `results/nelton_m1102_table36_reproduction_summary.json`.


A second detail should remain visible in the source ledger: the thesis symbol glossary describes `beta` as the drift angle at the centre of gravity, whereas Equation 32 relates it to the midship lateral velocity `v_m`. The current best branch uses the midship relation implied by Equation 32 and the sign implied by Figure 13. The small non-zero xG makes the difference modest for M1102, but the precise beta reference point should be confirmed before claiming an exact equation transcription.
