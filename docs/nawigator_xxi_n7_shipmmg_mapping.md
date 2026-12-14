# Nawigator XXI N7 → ShipMMG mapping and reproduction-readiness audit

**Status: blocked for exact reproduction. No executable configuration is supplied by this document.**  
**Role: independent full-scale, deep-water literature reference only. Not the thesis target cargo vessel.**

## 1. Executive result

The Kulbiej (2021) N7 paper reports:
- 16 tuned non-dimensional hull derivatives in Table 3;
- 20 maneuvering values in Table 4 when the 16 hull derivatives are combined with k0/k1/k2/R0;
- the principal rudder/propeller interaction terms needed by a standard 3-DOF ShipMMG parameter object;
- full-scale turning-circle indices at 15°, 25° and 35° rudder;
- one modified 10°/20° starboard-first zig-zag comparison.

The parameter ledger therefore has broad numerical coverage. It is not yet an executable, exact reproduction because the source contains unresolved particulars and model-equation differences.

Run the fail-closed audit:

    python scripts/validate_nawigator_n7_readiness.py --json-out results/nawigator_xxi_n7_readiness.json

The report deliberately returns 'blocked_exact_reproduction'. It never writes a parameter YAML or runs MMG.

## 2. ShipMMG basic-parameter mapping

The table below distinguishes values printed in the N7 paper from values that require derivation. All values retain the N7 paper's own Lpp basis until the Lpp conflict is resolved.

| ShipMMG field | N7 source / mapping | Status |
|---|---|---|
| L_pp | 56.85 m in N7 Table 1; 54.13 m in official and 2016 sources | **Conflict — blocking** |
| B | 10.50 m | Source value |
| d | 3.14 m in N7 paper; 3.15 m official; 3.15–3.20 m in 2016 source | **Source variation** |
| x_G | 0.00 m | Source value |
| D_p | 2.26 m | Source value |
| m | rho × 1,126 m³ | Derived; density not specified in N7 table |
| I_zG | m × 13.75² | Derived from reported radius of gyration |
| A_R | 5 m² | Source value |
| η | 0.624 | Source value |
| m_x | 0.033 × m | Derived from reported ratio |
| m_y | 0.9 × m | Derived from reported ratio |
| J_z | 0.9 × I_zG | Derived from reported ratio |
| f_α | 2.75 | Source value |
| ϵ | 1.09 | Source value |
| t_R | 0.39 | Source value |
| x_R | -0.500 × Lpp | Derived from x′R |
| a_H | 0.31 | Source value |
| x_H | -0.46 × Lpp | Derived from x′H |
| γ_R_minus | 0.40 | Source value |
| γ_R_plus | 0.64 | Source value |
| l_R | -0.71 | Source value |
| κ | 0.50 | Source value |
| t_P | 0.20 | Source value |
| w_P0 | 0.24 | Source value |
| x_P | (3 m forward of AP − Lpp/2) / Lpp | Derived from DAGA propeller location and selected Lpp basis; sign/origin must be confirmed |

The N7 paper reports displacement **volume** 1,126 m³, not a directly reported mass. If, only for a provisional engineering calculation, rho=1,025 kg/m³ is assumed:

- m = 1,154,150 kg;
- I_zG = 218,206,484.375 kg·m²;
- m_x = 38,086.95 kg;
- m_y = 1,038,735 kg;
- J_z = 196,385,835.9375 kg·m².

These values are derived under an explicit density assumption, not measured ship mass properties. The 1,025 kg/m³ value must not be represented as the measured density of the May 2021 trial.

Using the N7 paper's Lpp=56.85 m and the DAGA 2017 propeller position 3 m forward of AP gives x_P=-25.425 m and x′P=-0.44722955. Using official Lpp=54.13 m instead gives x_P=-24.065 m and x′P=-0.44457787. Neither is printed as x′P in N7 Table 4.

## 3. Maneuvering-parameter mapping

The 16 non-dimensional hull derivatives in Table 3 map one-to-one to the ShipMMG maneuvering fields:

| ShipMMG field | N7 value | Source |
|---|---:|---|
| X_vv_dash | -0.0521 | Table 3 |
| X_vr_dash | 0.0759 | Table 3 |
| X_rr_dash | -0.0007 | Table 3 |
| X_vvvv_dash | 0.3487 | Table 3; fourth-order v term confirmed from the PDF table image |
| Y_v_dash | -0.0579 | Table 3 |
| Y_r_dash | 0.1605 | Table 3 |
| Y_vvv_dash | -0.3446 | Table 3 |
| Y_vvr_dash | -0.1642 | Table 3 |
| Y_vrr_dash | -1.4168 | Table 3 |
| Y_rrr_dash | -2.0690 | Table 3 |
| N_v_dash | -0.1588 | Table 3 |
| N_r_dash | -0.0764 | Table 3 |
| N_vvv_dash | -1.1181 | Table 3 |
| N_vvr_dash | -0.0242 | Table 3 |
| N_vrr_dash | -1.2894 | Table 3 |
| N_rrr_dash | -0.3686 | Table 3 |
| k_0 | 0.2931 | Table 4 |
| k_1 | -0.2753 | Table 4 |
| k_2 | -0.1385 | Table 4 |
| R_0_dash | -0.0138 | Table 4; **sign convention unresolved** |

### 3.1 R0 sign conflict

The N7 paper's hull-force equation on printed page 472 writes the longitudinal coefficient as:

    X'_H = -R'_0 + X'vv v'^2 + X'vr v'r' + X'rr r'^2 + X'vvvv v'^4

Table 4 on printed page 484 reports 'R0 = -0.0138'.

Stock ShipMMG also evaluates the resistance contribution as '-R_0_dash', and its reference examples use a positive resistance coefficient. Directly copying -0.0138 into the stock ShipMMG field would reverse the sign of the zero-drift resistance contribution.

Do not silently flip this value. Obtain author clarification or the original N7 implementation before claiming a faithful mapping.

## 4. Source and equation conflicts that block exact reproduction

### 4.1 Principal dimensions

- N7 paper: Lpp=56.85 m, draft=3.14 m.
- Maritime University official particulars: Lpp=54.13 m, draft=3.15 m.
- Gaggero et al. (2016): Lpp=54.13 m, draft=3.15–3.20 m.

Do not average these values or mix the N7 derivatives with official Lpp without re-identification.

### 4.2 Propeller pitch and operating point

- N7 Table 1: P/D=0.924, n=3.7 rev/s.
- Gaggero (2016) and ITTC (2021): P/D=0.942.
- Weryk (2017) describes a separate acoustic measurement at 79% pitch and 860 engine rpm with 3.75 reduction ratio; this is not evidence that the N7 manoeuvring trial used the same pitch setting.
- Weryk's propeller table lists 240 rpm as a propeller characteristic; it must not be conflated with the separate 79%-pitch measurement or N7's 3.7 rev/s.

The N7 turning trial is described as full-ahead pitch, but the exact CPP pitch percentage is not stated. The current project ShipMMG adapter accepts propeller shaft rate and does not expose a dynamic CPP pitch actuator.

### 4.3 Wake-fraction equation mismatch

N7 uses:

    (1-w_P)/(1-w_P0) = 1 + (1-exp(-C1*abs(beta_P)))*(C2-1)

with 'beta_P = beta - x′P*r′'.

N7 Table 4 lists C1=2.0, C2 for betaP>0=1.6, and C1 for betaP<0=1.1, but does not clearly provide C2 for betaP<0.

The inspected stock ShipMMG implementation instead uses:

    w_P = w_P0 * exp(-4*(beta - x_P*r_dash)**2)

These are different wake models. Stock ShipMMG cannot be described as an exact N7 equation reproduction. A custom N7 wake-law implementation would still require the missing negative-branch C2 or an author-confirmed alternative.

### 4.4 Rudder model

The N7 paper identifies the vessel's rudder as a Becker rudder, but its Section 2.3 describes the generic MMG conventional stern-rudder force model. The equivalence of that generic model and this particular Becker rudder arrangement has not been independently established.

### 4.5 Water depth and environmental scope

The N7 full-scale turning trials were conducted in the Baltic Sea at depth greater than 30 m, treated by the paper as deep water for a draft of about 3 m. This dataset does not validate inland shallow-water, bank-effect, squat, or confined-channel behaviour.

## 5. What can be reproduced now?

| Task | Current readiness |
|---|---|
| Transcribe 16 N7 hull derivatives | Ready; source table checked |
| Transcribe Table 4 rudder/propeller values | Ready with listed omissions/conflicts |
| Build a non-executable ShipMMG field mapping | Ready |
| Exact N7 wake-law implementation | Blocked by missing negative-branch C2 and backend mismatch |
| Exact resistance mapping | Blocked by R0 sign conflict |
| Exact CPP operating-point reproduction | Blocked by missing N7 pitch setting |
| Full trajectory/time-history validation | Blocked; full NMEA/CSV time history is not a public download |
| Compare published turning indices | Possible after explicit model/parameter assumptions; label as approximate reproduction, not exact validation |
| Inland shallow-water validation | Not supported by N7; requires separate data/model |

## 6. Published validation data that can be used as reference targets

Kulbiej (2021), Table 2, reports full-scale turning-circle measurements:

| Rudder | Stable u (m/s) | Stable v (m/s) | Stable r (rad/s) | D/L | Advance/L | Tactical diameter/L |
|---:|---:|---:|---:|---:|---:|---:|
| 35° | 1.88 | -0.43 | 0.048 | 1.2 | 2.2 | 2.2 |
| 25° | 2.41 | -0.59 | 0.047 | 1.8 | 3.1 | 2.7 |
| 15° | 3.20 | -0.71 | 0.035 | 3.3 | 3.9 | 3.7 |

For the modified 10°/20° starboard-first zig-zag, the paper reports experimental first/second overshoot angles 19°/19° and advance/L=2.70, compared with simulation 21°/11° and 2.79.

The standard 10°/10° and 20°/20° zig-zag entries in Table 5 have no experimental overshoot data; they are simulation-only and must not be presented as real full-scale validation.

## 7. Recommended author clarification request

The paper lists the corresponding author's email as ekulbiej@gmail.com.

The highest-value questions are:
1. Which Lpp was used in the actual N7 numerical implementation: 56.85 m or 54.13 m?
2. Is Table 4's R0=-0.0138 signed as printed, or should the stock MMG resistance coefficient be +0.0138?
3. What is C2 for betaP<0, and is C1=1.1 the intended negative-branch C1?
4. What x′P and coordinate origin were used in the N7 code?
5. What CPP pitch percentage and shaft rate correspond to the N7 turning-circle simulation?
6. Which P/D value is correct for the N7 open-water KT coefficients: 0.924 or 0.942?
7. Can the original Navdec NMEA time histories or processed turning-circle/zig-zag CSV data be shared?

Until these questions are resolved, keep the N7 ledger non-executable and keep it separate from the thesis target-vessel configuration.
