# Nawigator XXI N7 reference-vessel parameter audit

**Status:** literature values transcribed and cross-checked. An executable ShipMMG configuration is intentionally blocked pending resolution of source conflicts and missing inputs.  
**Role:** full-scale, deep-water MMG literature reference only. It is not the thesis target cargo vessel.

## 1. Decision summary

Nawigator XXI is a useful independent MMG reference because the 2021 N7 paper reports 16 hull derivatives, propeller/rudder interaction coefficients, and full-scale turning-circle and modified zig-zag comparisons.

It is not a match for the thesis target vessel:
- it is a research/training vessel, not an ordinary cargo/multipurpose ship;
- the university reports deadweight about 300 t, although ITTC reports displacement about 1,150 t;
- the N7 paper's Lpp conflicts with the university's official Lpp and an independent 2016 paper;
- Table 4 omits x'_P, and the negative-branch C2 wake parameter is not clearly provided;
- the paper does not publish the original complete manoeuvring NMEA/CSV time histories.

Use N7 as a separately labelled literature-reproduction benchmark only after the parameter conflicts are resolved. Do not copy it into configs/ship_parameters.yaml or label it as the target ship.

## 2. Source register

1. Kulbiej, E. (2021), “Full Sea Trial Based Estimation of Hydrodynamic Derivatives of a Research Vessel”, European Research Studies Journal, XXIV(Special Issue 4), pp. 469–489. DOI: https://doi.org/10.35808/ersj/2731. PDF: https://ersj.eu/journal/2731/download/Full%2BSea%2BTrial%2BBased%2BEstimation%2Bof%2BHydrodynamic%2BDerivatives%2Bof%2Ba%2BResearch%2BVessel.pdf
2. Maritime University of Szczecin, official Nawigator XXI particulars: https://pm.szczecin.pl/en/facilities/research-training-vessel/
3. Gaggero et al. (2016), “Ship propeller side effects: pressure pulses and radiated noise”, Noise Mapping 3, 295–315. DOI: https://doi.org/10.1515/noise-2016-0021
4. Weryk (2017), “Propeller pressure pulses influence on an underwater noise emission of the NAWIGATOR XXI vessel”, DAGA 2017: https://pub.dega-akustik.de/DAGA_2017/data/articles/000493.pdf
5. ITTC Specialist Committee on Hydrodynamic Noise, 2021 Final Report: https://www.ittc.info/media/9500/sc-hydrodynamicnoise.pdf
6. Yang & el Moctar (2025), “A four-quadrant model for ship maneuvering in forward and backward motions”, Applied Ocean Research 164, 104779. DOI: https://doi.org/10.1016/j.apor.2025.104779
7. JICA, “Future Vessel Size of the IWT Fleet”, Chapter 19: https://openjicareport.jica.go.jp/pdf/11718418_02.pdf
8. Yoshimura et al. (2025), “Practical Maneuvering Prediction Method from the principal particulars of ship”, Journal of the Japan Society of Naval Architects and Ocean Engineers 41, pp. 21–33. DOI: https://doi.org/10.2534/jjasnaoe.41.21

## 3. Vessel identity and displacement

The 2021 N7 paper Table 1 reports:
- LOA 60.20 m;
- Lpp 56.85 m;
- B 10.50 m;
- draft 3.14 m;
- displacement volume 1,126 m³;
- radius of gyration about CG kzz 13.75 m;
- wetted surface 672 m²;
- block coefficient 0.623;
- service speed 5.91 m/s.

Independent and official sources report:
- official university LOA 60.30 m, Lpp 54.13 m, B 10.50 m, draft 3.15 m;
- Gaggero et al. (2016) LWL 55.16 m, Lpp 54.13 m, B 10.50 m, draft 3.15–3.20 m, displacement volume 1,126 m³, wetted surface 672 m², Cb 0.623;
- ITTC 2021 displacement about 1,150 t;
- official university deadweight about 300 t and GT 1,208.

### 3.1 Lpp conflict — blocking issue

| Source | Lpp |
|---|---:|
| Kulbiej (2021), N7 Table 1 | 56.85 m |
| Maritime University official particulars | 54.13 m |
| Gaggero et al. (2016), Table 1 | 54.13 m |

The N7 paper's value is about 5.025% longer than the official and 2016 values. The paper's nondimensional derivatives and trajectory indices use its length scale. Changing Lpp while retaining the N7 coefficients is not a harmless geometry edit: it changes nondimensional yaw rate, force/moment scaling and the physical meaning of the coefficients.

Keep two records separate:
- N7-PAPER-REPRO: preserve Lpp=56.85 m to reproduce the paper's own nondimensional model, while flagging that this conflicts with official ship particulars.
- N7-OFFICIAL-PARTICULARS: Lpp=54.13 m. The N7 coefficients must not be transferred to this length basis without author clarification or re-identification.

Do not average the two values.

### 3.2 Tonnage classification

Nawigator XXI is a research/training vessel. Its approximately 1,150 t displacement makes it useful as a similar-displacement reference, but its official deadweight is about 300 t. It is not a 1,000 DWT cargo ship and not an ordinary cargo vessel.

## 4. N7 hull hydrodynamic derivatives

Kulbiej (2021), Table 3, p. 482, reports the tuned N7 derivatives below. The table image confirms the fourth surge derivative is X'vvvv.

| Derivative | N7 |
|---|---:|
| X'vv | -0.0521 |
| X'vr | 0.0759 |
| X'rr | -0.0007 |
| X'vvvv | 0.3487 |
| Y'v | -0.0579 |
| Y'r | 0.1605 |
| Y'vvv | -0.3446 |
| Y'vvr | -0.1642 |
| Y'vrr | -1.4168 |
| Y'rrr | -2.0690 |
| N'v | -0.1588 |
| N'r | -0.0764 |
| N'vvv | -1.1181 |
| N'vvr | -0.0242 |
| N'vrr | -1.2894 |
| N'rrr | -0.3686 |

The coefficients were not simply copied from a generic ship. The paper used Yoshimura–Masumoto semi-empirical values as the starting point, performed sensitivity screening, then tuned groups of derivatives against full-scale turning indices. The paper reports cumulative error 4.273 for the initial set and 1.348 for N7.

This is a full-scale trial-tuned literature parameter set, but the paper does not report parameter confidence intervals or a formal covariance/identifiability analysis. Do not describe the values as having known statistical uncertainty.

## 5. N7 propeller, rudder and interaction parameters

Kulbiej (2021), Table 1 and Table 4:

| Parameter | Paper value |
|---|---:|
| Propeller diameter Dp | 2.26 m |
| Propeller rate n | 3.7 rev/s |
| Expanded area ratio AE/A0 | 0.673 |
| Pitch ratio P/D | 0.924 |
| Rudder projected lateral area AR | 5 m² |
| Rudder rate | 2.5 deg/s |
| Rudder flow parameter l'R | -0.71 |
| eta | 0.624 |
| epsilon | 1.09 |
| kappa | 0.5 |
| f_alpha | 2.75 |
| tR | 0.39 |
| aH | 0.31 |
| x'H | -0.46 |
| x'R | -0.500 |
| xG | 0 |
| tP | 0.2 |
| wP0 | 0.24 |
| k0 | 0.2931 |
| k1 | -0.2753 |
| k2 | -0.1385 |
| R0 | -0.0138 |
| C1 | 2.0 |
| C2 for betaP > 0 | 1.6 |
| C1 for betaP < 0 | 1.1 |
| gammaR for betaP < 0 | 0.4 |
| gammaR for betaP > 0 | 0.64 |
| mx/m | 0.033 |
| my/m | 0.9 |
| Jzz/IzzG | 0.9 |

The paper identifies the ship as having a four-blade controllable-pitch propeller and a Becker rudder.

### 5.1 Propeller pitch-ratio conflict

| Source | P/D |
|---|---:|
| Kulbiej (2021), Table 1 | 0.924 |
| Gaggero et al. (2016), propeller table | 0.942 |
| ITTC 2021 report | 0.942 |

The difference may relate to the CPP pitch definition or operating condition, but the sources inspected do not resolve it. Preserve both source values and ask the author/ship owner which value was used for N7.

### 5.2 Propeller longitudinal position x'_P

The N7 paper's wake-fraction equation uses betaP = beta - x'_P r', but Table 4 does not list x'_P.

Weryk (2017), DAGA Table 1, reports the propeller centre 3 m forward of the aft perpendicular. With amidships as origin and positive x forward, a geometry-derived estimate is:
xP = 3 - Lpp/2, x'_P = xP/Lpp.

This gives:
- using official Lpp=54.13 m: xP=-24.065 m, x'P=-0.44458;
- using N7 paper Lpp=56.85 m: xP=-25.425 m, x'P=-0.44723.

These are derived values from the propeller arrangement and the chosen Lpp basis, not values printed in N7 Table 4. The origin/sign convention and exact propeller reference point should be confirmed before execution.

### 5.3 Wake-correction branch incompleteness

The N7 paper gives C1=2.0, C2 for betaP>0 =1.6 and C1 for betaP<0 =1.1, but does not clearly provide C2 for betaP<0. The full asymmetric wake correction is therefore not unambiguously reproducible from the published table alone.

Do not invent C2 for the negative branch. A separate fixed-wake approximation using wP0 may be implemented as an explicitly different model variant, not as an exact N7 reproduction.

### 5.4 CPP operating point

N7 is fitted to a controllable-pitch propeller. The N7 paper reports n=3.7 rev/s, while the DAGA 2017 propeller information reports 240 rpm as a propeller characteristic and a separate measurement condition of 860 engine rpm with a 3.75 reduction ratio and 79% pitch. These are different documented contexts and must not be collapsed into one universal shaft-rate/pitch setting.

The current project adapter accepts propeller rate but does not expose a dynamic CPP pitch actuator input. A fixed-pitch/fixed-pitch-setting reproduction can only be claimed for a clearly specified operating point.

## 6. Derived mass and inertia — assumption-labelled only

The paper reports displacement volume and kzz but not a complete mass/inertia record. If, solely for a provisional calculation, seawater density is assumed to be 1,025 kg/m³:
- m = rho * displacement volume = 1,154,150 kg;
- IzzG = m * kzz² = 218,206,484 kg m²;
- mx = 0.033 m = 38,087 kg;
- my = 0.9 m = 1,038,735 kg;
- Jzz = 0.9 IzzG = 196,385,836 kg m².

These are derived estimates, not directly reported ship measurements. The water density used in the 2021 manoeuvring trial is not stated in the N7 parameter table. Do not put 1,025 kg/m³ into a source-backed target-vessel configuration without marking it as an assumption.

## 7. Full-scale manoeuvring evidence

Kulbiej (2021) reports full-scale trials on 19 May 2021 in the Baltic Sea near Swinemünde:
- water depth greater than 30 metres, treated as deep water for draft about 3 m;
- average wind 10 knots, NW, smooth sea;
- current treated as negligible based on speed-through-water versus speed-over-ground readings;
- hand steering;
- 35° starboard turning circle at full-ahead pitch, initial speed 5.91 m/s, initial heading 000°.

Table 2 reports measured turning indices:

| Rudder | us (m/s) | vs (m/s) | rs (rad/s) | D/L | Advance/L | Tactical diameter/L |
|---:|---:|---:|---:|---:|---:|---:|
| 35° | 1.88 | -0.43 | 0.048 | 1.2 | 2.2 | 2.2 |
| 25° | 2.41 | -0.59 | 0.047 | 1.8 | 3.1 | 2.7 |
| 15° | 3.20 | -0.71 | 0.035 | 3.3 | 3.9 | 3.7 |

The paper tuned N7 using turning-circle indices and compared the resulting trajectory and velocities. It then compared a modified 10°/20° starboard-first zig-zag:
- experimental first overshoot 19°, simulation 21°;
- experimental second overshoot 19°, simulation 11°;
- experimental advance/L 2.70, simulation 2.79.

The paper's 10°/10° and 20°/20° zig-zag plots are simulations; Table 5 marks their experimental overshoot angles as unavailable. Do not cite those standard zig-zags as real full-scale validation.

### 7.1 Raw-data availability

The 2021 paper states that Navdec recorded NMEA strings from the ship's pilot plug and provides one example message. It says the messages contain position, heading, course over ground, speed through water and speed over ground. The paper does not provide a downloadable complete raw CSV/NMEA time history for the manoeuvring trials.

Therefore the published indices and plotted trajectories support literature-based reproduction checks, but do not satisfy the project's canonical complete-trial CSV schema. The original data may require an author or ship-owner request.

## 8. Cross-water reference architecture

No single public vessel found in this audit simultaneously matches a 1,000 t displacement ordinary cargo/multipurpose ship, provides complete standard-MMG coefficients, and publishes downloadable raw full-scale manoeuvring time histories for both inland and coastal waters.

Use distinct reference roles:

1. **Nawigator XXI N7 — deep-water full-scale MMG reference.** Useful for reproducing a published MMG parameter set and its Baltic turning/modified-zig-zag indices. It is a research vessel, not the target cargo ship, and its trial is deep water only.
2. **Rhine inland bulk carrier — inland/shallow-water manoeuvring reference.** Yang & el Moctar (2025) report a 2,478.451 t, 105 m x 9.5 m x 2.8 m, single-screw/twin-rudder ducted-propeller vessel, with RANS-based captive-model coefficients and full-scale GNSS/IMU/rudder-sensor trials. The model is an extended Abkowitz four-quadrant model, not standard MMG. Its full-scale trial draft was 2.5 m while coefficients were estimated at 2.8 m. It is a strong environmental/actuator reference, not a size-matched target parameter set.
3. **650 DWT VIWA sea-cum-river vessel — geometry envelope only.** JICA Table 19.1.8 reports 51.50 m length, 9.0 m breadth and 3.0 m draft. It does not report displacement volume, MMG coefficients or manoeuvring trials. Do not convert its DWT to displacement using a generic statistical factor and treat the result as measured.
4. **Yoshimura et al. (2025) — initial hull-derivative estimation method.** The paper uses a database of more than 30 captive-model-test ships and regression formulas based on L/B, B/d, Cb, and trim-related variables. It is a defensible source for empirical priors when target particulars are available, not a replacement for target-specific validation.

The target propulsion architecture remains unknown. Do not select single-screw/single-rudder, single-screw/twin-rudder or twin-screw/twin-rudder as a fact until vessel design data are available.

## 9. Reproduction gates

Before creating an executable N7 configuration:
1. obtain author clarification of the 56.85 m versus 54.13 m Lpp conflict;
2. confirm the pitch ratio and CPP operating setting used for N7;
3. obtain/confirm C2 for betaP<0 or explicitly select a different fixed-wake model variant;
4. confirm the xP reference point/sign convention and the derived xP/Lpp;
5. choose and document the water density for the reproduction;
6. confirm the Becker rudder representation and adequacy of the standard MMG rudder-force model;
7. preserve the paper's N7 coefficients only with the exact length/reference basis to which they belong.

Until these gates are satisfied, this audit is a source ledger, not a ready-to-run parameter file.


## 10. ShipMMG mapping and additional blocking findings

A field-by-field mapping is documented in [Nawigator XXI N7 → ShipMMG mapping and reproduction-readiness audit](nawigator_xxi_n7_shipmmg_mapping.md). It remains a non-executable mapping.

The original PDF was rechecked at page-image level:
- Table 3 confirms the surge derivative is X'vvvv (fourth-order v term), value 0.3487.
- Table 4 confirms R0=-0.0138 as printed.
- The hull-force equation on printed page 472 uses -R0. Stock ShipMMG also subtracts R_0_dash and expects a positive resistance coefficient in its examples. The sign cannot be silently flipped.
- N7's C1/C2 wake-fraction equation differs from stock ShipMMG's Gaussian wake model. The negative-branch C2 is not given clearly.
- The N7 ship is CPP-equipped, while the current ShipMMG adapter does not expose a dynamic pitch input.
- The paper describes a Becker rudder but presents a generic conventional-rudder force equation.

The audit script scripts/validate_nawigator_n7_readiness.py checks the ledger and reports exact-reproduction readiness. It never creates a configuration or runs MMG. The correct result at present is blocked_exact_reproduction.


## 11. Additional cargo-vessel MMG reference and target-ship screening update (2026-12-08)

A further cargo-type standard-MMG captive-test reference has been identified:
Kołodziej & Hoffmann (2024), *Determination of Propeller-Rudder-Hull Interaction Coefficients in Ship Manoeuvring Prediction*, DOI 10.2478/pomr-2024-0032. It uses a 1:25 single-propeller/single-rudder container cargo ship with Lpp=155.4 m, B=26.6 m, d=8.1 m, Cb=0.64. PMM captive tests and RANS virtual captive tests support the interaction-coefficient comparison. It is a methodology reference only; its scale is far from the target.

The JICA Chapter 19 source has been rechecked at table level. Table 19.1.6 lists actual sea-cum-river vessel classes and dimensions; Table 19.1.8 lists VIWA standard dimensions; Table 19.1.7 lists actual registered 905–1,100 DWT sea vessels, including MINH TUAN 02 (1,002 DWT). None of these tables provides displacement hydrostatics or MMG coefficients. DWT must not be converted into a claimed actual displacement using a generic regression.

The Yoshimura et al. (2025) MMG regression database is described in the article text as 32 ship conditions from 30 single-propeller/single-rudder ship models. This is not automatically applicable to a twin-rudder or twin-propeller target. The J-STAGE record reports no supplementary material.

See public_reference_vessel_screening_2026-12-08.md for the full evidence ledger and author-data request plan.
