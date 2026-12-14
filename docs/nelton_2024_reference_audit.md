# Nelton 2024 cargo-ship MMG reference audit

**Audit date:** 2026-12-09  
**Reference:** Kołodziej & Hoffmann (2024), DOI 10.2478/pomr-2024-0032.  
**Status:** published parameter ledger complete for reported values; exact executable reproduction blocked.  
**Role:** independent standard-MMG cargo-ship literature benchmark, not the thesis target vessel.

## 1. Decision

The paper is a strong public reference for an independent cargo-ship MMG implementation. It provides:
- the main particulars at full and model scale;
- all 16 hull hydrodynamic derivatives used in the manoeuvring prediction;
- three sets of propeller-rudder-hull interaction coefficients (model-test, numerical and regression);
- resistance, nominal wake, thrust deduction and added-mass ratios;
- published 35-degree turning and 10/10 zig-zag prediction indices.

It is **not** a complete downloadable executable MMG parameter set. Several inputs required by the paper's own equations are not tabulated, and there are unresolved model-scale/full-scale and parameter-set issues. No target-vessel values may be inferred from it.

The source ledger is stored at:

`data/reference_vessels/nelton_2024/parameter_audit.yaml`

It is explicitly non-executable. The fail-closed audit is:

`python scripts/validate_nelton_2024_readiness.py`

## 2. Vessel and model particulars

The paper studies a Nelton-designed container-type cargo ship with one counter-clockwise (left-handed) propeller and one NACA 0020 rudder. Captive tests were performed at 1:25 model scale.

| Particular | Full scale | Model scale |
|---|---:|---:|
| Lpp | 155.4 m | 6.22 m |
| Waterline breadth | 26.6 m | 1.06 m |
| Draft | 8.1 m | 0.32 m |
| Block coefficient | 0.64 | 0.64 |
| xG from midship | -1.5 m | -0.06 m |
| kyy/Lpp | 0.25 | 0.25 |
| Propeller diameter | 5.8 m | 0.23 m (rounded) |
| Rudder movable projected area | 25 m² | 0.04 m² |
| Rudder height | 5.8 m | 0.23 m (rounded) |
| Rudder rate | 11.6 deg/s | 2.32 deg/s |

The model-scale diameter and rudder height obtained by exact division by 25 are 0.232 m; the paper rounds both to 0.23 m.

The paper does not report the model displacement mass or the test water density. The geometric product Lpp × B × T × Cb is not a measured hydrostatic displacement and must not be silently used as one.

## 3. Published hull derivatives

The paper expresses the hull forces using drift angle `beta` and non-dimensional yaw rate `r' = r Lpp / U`, not directly in the same polynomial basis as every backend.

| Derivative | Published value | Derivative | Published value |
|---|---:|---|---:|
| X'ββ | -0.005272 | N'β | 0.06875 |
| X'βr | -0.08195 | N'βββ | -0.20230 |
| X'rr | -0.01078 | N'ββr | -0.13670 |
| X'ββββ | 0.77760 | N'rr | -0.03422 |
| Y'β | 0.18040 | N'r | -0.02331 |
| Y'r | 0.05170 | N'rrr | -0.01151 |
| Y'βββ | 0.79600 | Y'ββr | -0.05040 |
| Y'βrr | 0.21070 | Y'rrr | 0.01329 |

This is 16/16 reported hull derivatives. Preserve the original beta/r-prime basis. A direct copy into `X_vv_dash`, `Y_v_dash` and related ShipMMG fields is not an exact mathematical mapping: the paper's drift-angle variable and the backend's lateral-velocity ratio are not identical at finite drift.

The paper also states that its polynomial coefficients include added masses while Table 4 separately lists added-mass ratios. The exact source implementation's treatment must be checked before porting the coefficients into another solver; do not assume a translation that may double-count or omit added-mass contributions.

## 4. Propeller and rudder interaction parameters

### 4.1 Model-test-derived interaction set

| Parameter | Value |
|---|---:|
| tR | 0.277 |
| aH | 0.292 |
| x'H | -0.412 |
| epsilon | 1.140 |
| kx | 0.55 |
| gammaR+ | 0.52 |
| gammaR- | 0.60 |
| l'R | **not reported** |

### 4.2 Numerical interaction set

| Parameter | Value |
|---|---:|
| tR | 0.334 |
| aH | 0.293 |
| x'H | -0.414 |
| epsilon | 1.158 |
| kx | 0.55 |
| gammaR+ | 0.67 |
| gammaR- | 0.80 |
| l'R | -0.82 |

The model-test l'R is blank because the authors state it could not be obtained from the model test due to measurement-range limitations. Do not fill the blank with the numerical value -0.82 and still label the set as model-test-derived.

There is also a notation ambiguity: Table 3 reports kx, while Equation 33 uses kappa. The article does not explicitly establish that the two symbols are identical.

### 4.3 Rudder lift gradient

The paper gives:

`f_a = 6.13 Lambda / (2.25 + Lambda)`, `Lambda = h_R^2/A_R`.

Using the published full-scale rudder geometry gives Lambda = 1.3456 and a derived `f_a ≈ 2.29406`. This is a derived value from the paper's formula, not an independently measured coefficient.

The physical rudder arm xR is not explicitly measured in the paper; it says the conventional value is usually -0.5 Lpp. Treat that only as a conventional assumption, not as a vessel-specific drawing measurement.

## 5. Missing propulsion and dynamic inputs

The paper's own equations require the following information that is not supplied as numerical values in its parameter tables:

1. **Propeller open-water KT(J):** Equation 15 uses a fourth-order polynomial with k0 through k4. The paper states that open-water tests were performed, but does not publish the five fitted coefficients or a machine-readable curve.
2. **Propeller longitudinal location xP':** Equation 18 uses `beta_P = beta - xP' r'`, but xP' is not listed.
3. **Model mass and water density:** needed to establish dimensional rigid-body mass/inertia and dimensional added masses. Neither is reported in the parameter table.
4. **Model-test lR':** absent from the model-test interaction set.
5. **kx/kappa notation:** equivalence is not explicitly defined.
6. **Scale of the manoeuvring simulation:** Table 1 gives 11.6 deg/s at full scale and 2.32 deg/s at model scale. The manoeuvring-prediction paragraph later states 11.6 deg/s together with 9.3 rps, without unambiguously stating the simulation scale. This must be clarified rather than guessed.

The paper reports `wP0 = 0.367`, `tP = 0.255`, `m'x = 0.01870`, `m'y = 0.14430` and `J'z = 0.00480`. These values alone do not close the missing inputs above.

## 6. What Table 5 actually validates

Table 5 presents manoeuvring indices produced by simulations using three parameter-acquisition approaches:
- model-test-derived interaction coefficients;
- numerical/CFD-derived interaction coefficients;
- merchant-vessel regression coefficients.

For the model-test-derived coefficient set, the reported predictions are:

| Metric | Starboard | Portside |
|---|---:|---:|
| Advance/Lpp | 2.97 | 3.02 |
| Tactical diameter/Lpp | 2.94 | 3.03 |
| First 10/10 overshoot | 8.4 deg | 7.4 deg |
| Second 10/10 overshoot | 10.9 deg | 12.8 deg |
| t'A | 1.52 | 1.56 |

**These are simulated prediction results, not independent free-running model-test measurements.** The paper's PMM captive tests are real experiments used to identify the coefficients; Table 5 is the output of manoeuvring simulations using those coefficient sets. The article does not provide independent free-running time histories against which to claim physical trajectory validation.

The paper also reports that numerical interaction coefficients overpredict turning indices and underpredict zig-zag overshoot relative to the model-test-derived coefficient set. This makes the paper useful for studying parameter-source sensitivity, even before a full independent reproduction is possible.

## 7. Backend decision

Do not use the current generic `ShipMMGAdapter.from_parameter_dicts()` path as an exact Nelton reproduction without an equation-level audit:
- hull derivatives are expressed in beta/r-prime basis;
- the paper's propeller wake law is `wP = wP0 exp(-4 betaP^2)`;
- the paper's rudder inflow law uses its own epsilon, eta, kx/kappa and lR' definitions;
- model-test lR' is missing;
- the open-water KT polynomial is missing;
- the paper's scale basis for the reported rudder rate and propeller rate is ambiguous.

A faithful implementation would require either the authors' original model/parameter file or a separately implemented equation set with all missing source inputs resolved. It must not silently substitute the stock ShipMMG wake model or convert beta derivatives to v-prime derivatives by copying numbers.

## 8. Recommended next action

No request is needed to obtain the published tables; they are already open access. Do not send a broad request asking for the published parameters again.

If exact replication remains a priority, one narrowly scoped email to the corresponding author is justified. Ask only for:
1. the five fitted propeller open-water KT(J) coefficients or digitized source curve;
2. model displacement mass and tank-water density;
3. propeller longitudinal position xP' and coordinate origin;
4. model-test lR' or confirmation of what value was used in the model-test-derived manoeuvring simulations;
5. whether kx in Table 3 is the kappa in Equation 33;
6. the actual scale basis used for the 9.3 rps and 11.6 deg/s manoeuvring prediction condition;
7. confirmation of the treatment of added-mass contributions in the hull polynomial and equations of motion;
8. any original Simulink parameter file or processed manoeuvring time histories.

Until those items are resolved, use the paper for published-parameter analysis and method comparison only. Keep the source ledger non-executable and keep Nelton separate from the thesis target vessel.


## 9. Companion PhD thesis located on 2026-12-09: prior missing-data assessment superseded for the M1102 CFD set

The public 2024 PhD thesis by the same author identifies the same Nelton cargo model as **M1102** and supplies an expanded primary dataset. See the detailed audit at `docs/nelton_m1102_phd_thesis_audit.md` and the separate ledger at `data/reference_vessels/nelton_m1102_phd_2024/parameter_audit.yaml`.

The thesis publicly supplies:
- model displacement volume 1.362 m³, Lpp 6.217 m, T_M 0.324 m, xG -0.057 m and kzz/Lpp 0.25;
- CP401 four-bladed left-handed CPP, P/D0.7=0.960, and Appendix 1 fourth-order KT(J)/KQ(J) coefficients;
- xP/Lpp=-0.491, xR/Lpp=-0.5, tP=0.211 and wP0=0.279;
- Table 35 CFD-derived hull derivatives, added masses and full rudder/propeller interaction parameters, including lR/Lpp=-0.55;
- Table 36 comparisons between numerical prediction and independent free-running model tests for 35-degree turning, 10/10 and 20/20 zig-zag.

This means the journal paper's missing propeller curve, propeller position and model displacement volume are available in the companion thesis. The model-test lR gap in the **journal article's PMM interaction set** remains a gap, but the thesis Table 35 provides a separate CFD-based set with lR. Do not fill the PMM gap by copying the CFD value.

**Critical version separation:** the thesis Table 35 set is not the same as the journal paper Tables 3–4. For example, journal tP/wP0 are 0.255/0.367; thesis Table 35 uses 0.211/0.279. Use the thesis Table 35 set to reproduce the thesis Table 36 numerical predictions. Do not mix these values.

**Remaining source conflict:** thesis Table 35 reports R0'=-0.0149, but the printed hull-force equation subtracts R0'. Table 1 gives physical resistance +40.7 N. Preserve both explicit sign branches and compare with Table 36 before claiming reproduction.

**Revised acquisition decision:** no broad request to obtain the M1102 published parameter set or CP401 open-water curve is required. A narrow author query is only justified if the R0 sign convention, original Simulink source or raw free-running CSV/NMEA time histories remain necessary after the two sign branches have been tested.
