# Public reference-vessel screening for a 1,000 t displacement inland/coastal cargo vessel

**Screening date:** 2026-12-08  
**Research target:** approximately 1,000 t displacement; ordinary cargo / multipurpose / sea-river cargo vessel; inland and coastal operation.  
**Propulsion:** unknown. No architecture is assumed.

## 1. Decision summary

No public source identified so far provides one vessel that simultaneously has:
- approximately 1,000 t displacement;
- ordinary cargo / multipurpose / sea-river service;
- suitability for both inland and coastal waters;
- a complete, source-traceable standard-MMG parameter set;
- full-scale manoeuvring trials; and
- downloadable original trial time histories.

The research should therefore keep separate reference roles rather than assemble a fictitious hybrid vessel:

1. **Nawigator XXI N7:** deep-water, full-scale, trial-tuned standard-MMG literature reference. Displacement about 1,150 t, but research/training vessel with official DWT about 300 t. Exact reproduction remains blocked by source and equation conflicts.
2. **Kołodziej & Hoffmann (2024) container cargo ship:** a genuine cargo-type standard-MMG captive-model-test and coefficient-identification reference, but far larger than the target (Lpp 155.4 m, B 26.6 m, d 8.1 m). Useful for MMG interaction-coefficient methodology, not target-scale transfer.
3. **Rhine inland bulk carrier (Yang & el Moctar, 2025):** real inland bulk carrier with full-scale trials and RANS-based captive-model coefficients. It is a single-screw/twin-rudder ship using an extended Abkowitz four-quadrant model, not standard MMG; full-scale trial depth is described as deep for the ship. Useful for inland actuator/propulsion and manoeuvring evidence, not a direct MMG parameter set.
4. **VIWA/JICA sea-cum-river ship particulars:** useful geometry and service-class evidence, but the published figures are DWT and dimensions, not displacement, hydrostatics, MMG coefficients or manoeuvring trials.
5. **Yoshimura et al. (2025):** a recent empirical MMG-derivative estimation method based on more than 30 single-propeller/single-rudder ship-model captive-test conditions. Useful only as a labelled empirical prior within its documented architecture/domain; it is not a target-ship test dataset.

Do not populate the target-vessel parameter YAML from any cross-vessel combination.

## 2. JICA / VIWA: actual sea-river and cargo-vessel evidence

Primary source: JICA, *Future Vessel Size of the IWT Fleet*, Chapter 19, Tables 19.1.6–19.1.8 and the Vietnam Register table 19.1.7.

### 2.1 Sea-cum-river vessel dimensions

Table 19.1.6, sourced to TUCIW (Ninh Binh Port), reports:

| DWT | Length | Breadth | Height | Draft | Speed | Reported power |
|---:|---:|---:|---:|---:|---:|---:|
| 500 | 42.0 m | 8.0 m | 3.1 m | 2.6 m | 13.9 km/h | not available |
| 600 | 59.0 m | 9.0 m | 2.9 m | 2.0 m | 14.8 km/h | 2 × 135 CV |
| 800 | 56.0 m | 10.0 m | 2.5 m | 2.0 m | 15.7 km/h | 2 × 225 CV |
| 1,000 | 73.7 m | 10.8 m | 3.9 m | 3.0 m | 16.7 km/h | 2 × 225 CV |

The 2 × power notation is not proof of two propeller shafts. It may indicate two engines; shaft/propeller arrangement must be confirmed from drawings or registry records.

### 2.2 VIWA standard sea-river vessel dimensions

Table 19.1.8 reports:

| DWT class | Length | Breadth | Draft | Air draft |
|---:|---:|---:|---:|---:|
| 200 | 36.35 m | 7.0 m | 1.95 m | 9.75 m |
| 400 | 48.50 m | 8.2 m | 2.8 m | 18.3 m |
| 650 | 51.50 m | 9.0 m | 3.0 m | 19.3 m |
| 1,000 | 80.75 m | 10.5 m | 3.0–3.2 m | 19.1 m |

These are DWT classes and standard dimensions. They do not report displacement volume/mass, Lpp, block coefficient, loading hydrostatics, propeller count, rudder arrangement, MMG derivatives or manoeuvring trial results.

**Important correction:** a generic DWT-to-displacement regression must not be used to claim the actual displacement of one of these vessels. A specific ship's displacement requires hydrostatic/loading data.

### 2.3 Actual registered sea vessels around 1,000 DWT

JICA Table 19.1.7, sourced to Vietnam Register 2000–2001, lists 30 sea vessels in the 905–1,100 DWT range. Examples include:

| Vessel | DWT | L | B | Draft |
|---|---:|---:|---:|---:|
| MINH KHAI 09 | 911 t | 53.14 m | 9.00 m | 3.60 m |
| QUOC VIET 09 | 993 t | 54.00 m | 8.62 m | 3.85 m |
| MINH TUAN 02 | 1,002 t | 53.75 m | 8.59 m | 3.80 m |
| QUANG VINH 07 | 1,046 t | 58.10 m | 9.30 m | 3.60 m |

Current vessel-information aggregators identify MINH TUAN 02 as a former name of TRUNG NGHIA 02, a general cargo ship, built 1998, with reported 1,002 DWT, GT 495, length about 54 m and beam about 9 m. These secondary records help link the historical register name to a present vessel identity, but they do not provide hydrostatic displacement or manoeuvring data.

This is a useful real cargo-ship lead for obtaining general arrangement, loading condition, shafting, rudder and trial records. It is not a 1,000 t displacement match merely because its DWT is 1,002 t.

## 3. Standard-MMG cargo ship captive-test reference

Kołodziej & Hoffmann (2024), “Determination of Propeller-Rudder-Hull Interaction Coefficients in Ship Manoeuvring Prediction,” *Polish Maritime Research*, 31(3), 15–24, DOI 10.2478/pomr-2024-0032.

Open article: https://doi.org/10.2478/pomr-2024-0032

The paper studies a Nelton-designed container-type cargo ship with a single left-handed propeller and one NACA 0020 rudder. The 1:25 model underwent PMM captive tests, with corresponding RANS virtual captive tests. It reports:

| Particular | Full scale |
|---|---:|
| Lpp | 155.4 m |
| Waterline breadth | 26.6 m |
| Draft | 8.1 m |
| Cb | 0.64 |
| xG from midship | -1.5 m |
| kyy/Lpp | 0.25 |
| Propeller diameter | 5.8 m |
| Rudder projected movable area | 25 m² |
| Rudder height | 5.8 m |

The paper provides hull derivatives, propeller/rudder interaction coefficients, added-mass estimates and comparisons of 35° turning and 10°/10° zig-zag results using model-test, numerical and regression-derived interaction coefficients. It is a useful method benchmark for comparing captive-test, CFD and empirical interaction estimates.

It is not target-scale evidence: Lpp is 155.4 m. The manoeuvring results are model-test-based prediction comparisons, not full-scale sea-trial validation of a 1,000 t vessel.

## 4. Recent MMG empirical formula database and architecture restriction

Yoshimura, Nakamura, Taniguchi & Yasukawa (2025), “Empirical formulas of hydrodynamic parameters for predicting ship maneuvering based on the MMG-model,” *Ocean Engineering* 337, 121831, DOI 10.1016/j.oceaneng.2025.121831.

The study establishes a database from captive-model tests covering 32 ship conditions (30 models; 30 full-load and 2 ballast conditions). The inspected article text describes the source models as **single-propeller and single-rudder** ships. Principal-particular inputs include L, B, draft, Cb and trim-related non-dimensional parameters. The formulas are validated against free-running model tests; for merchant ships the authors report materially improved predictions of advance, tactical diameter and zig-zag overshoot relative to conventional formulas.

This method is a candidate for empirical priors only if the target propulsion/rudder architecture and hull-form domain are compatible. It must not be silently applied to a twin-rudder or twin-propeller target. The J-STAGE page reports no supplementary material; the underlying 30-ship captive-test dataset has not been found as a public download. Request the coefficients, applicability range and data access from the authors.

Free-access J-STAGE article: https://www.jstage.jst.go.jp/article/jjasnaoe/41/0/41_21/_article/-char/en

## 5. Inland-waterway full-scale trial reference

Yang & el Moctar (2025), “A four-quadrant model for ship maneuvering in forward and backward motions,” *Applied Ocean Research* 164, 104779, DOI 10.1016/j.apor.2025.104779.

The case study is a 2,478.451 t inland bulk carrier, 105 m × 9.5 m × 2.8 m design draft, single-screw/twin-rudder with a ducted propeller. The paper reports RANS-based captive-model coefficient identification and full-scale GNSS/IMU/rudder-feedback trials, including acceleration/stopping, turning and zig-zag. The full-scale tests were in Hollands Diep at an average depth of about 8 m; the ship was ballasted to 2.5 m draft, while the coefficients were estimated for 2.8 m design draft. The paper describes this water depth as deep for the investigated ship. It is an extended Abkowitz four-quadrant model, not standard MMG.

Use it as an inland full-scale trial and twin-rudder/ducted-propeller reference, not as a source of standard-MMG coefficients.

## 6. Propulsion architecture decision

The target propulsion form remains **unknown**. The evidence does not justify selecting single-screw/single-rudder or single-screw/twin-rudder as a fact.

Keep at least three independent implementation branches available:
- single screw / single rudder;
- single screw / twin rudder;
- twin screw / twin rudder.

The 2025 Yoshimura empirical database is explicitly single-propeller/single-rudder. The 2024 container-cargo MMG paper is also single-propeller/single-rudder. The Rhine inland bulk carrier is single-screw/twin-rudder but uses an extended Abkowitz model. JICA's 2 × CV engine-power entries do not establish the number of shafts.

The target ship's propeller/rudder architecture must be selected from primary vessel documents, not by convenience of the available code.

## 7. Recommended evidence requests

### Request A — Nawigator XXI N7 author

Ask Eric Kulbiej for:
1. clarification of Lpp 56.85 m versus 54.13 m;
2. sign convention for R0=-0.0138 in Table 4 and the equation using -R0;
3. missing C2 for the negative betaP branch;
4. xP reference point and sign convention;
5. CPP pitch setting and shaft rate used for the N7 turning simulations;
6. P/D 0.924 versus 0.942;
7. original Navdec NMEA or processed turning/zig-zag time histories;
8. original N7 MMG implementation or a complete parameter file.

### Request B — Yoshimura et al. (2025)

Ask whether the authors can share:
1. the 30-ship/32-condition captive-test derivative database;
2. regression coefficients and exact equation definitions;
3. ship-type and principal-particular applicability ranges;
4. free-running validation data or benchmark outputs;
5. whether any model in the database is a small general-cargo or sea-river vessel close to the intended target's L/B, B/d and Cb.

### Request C — target-ship geometry and propulsion

For the JICA/VIWA sea-river reference or a specific registered cargo ship, seek:
- loading-condition displacement and hydrostatic tables;
- Lpp, LWL, B, T, Cb, trim and LCG;
- propeller count, shaft arrangement, propeller diameter/pitch/KT-KQ curves;
- rudder count, type, area, geometry and longitudinal position;
- steering-gear rate and angle limits;
- model tests or sea-trial manoeuvring booklet and raw data.

## 8. Selection recommendation

For the current research:
- Keep **Nawigator XXI N7** as the deep-water standard-MMG literature reference.
- Add **Kołodziej & Hoffmann (2024)** as a cargo-type MMG captive-test and interaction-coefficient method reference.
- Keep the **Rhine bulk carrier** as an inland single-screw/twin-rudder, four-quadrant Abkowitz and full-scale trial reference.
- Use **JICA/VIWA sea-river vessel data** only as a DWT/dimension/service envelope until displacement and propulsion particulars are obtained.
- Do not identify a final target ship or fill the target-vessel MMG YAML until a primary vessel specification is obtained.

**Current conclusion:** no exact-match, publicly downloadable complete dataset has been identified. The most useful next action is to request the N7 raw data and Yoshimura 30-ship database while pursuing primary particulars for a specific sea-river cargo vessel. The target's approximately 1,000 t displacement must be verified from hydrostatics, not inferred from DWT.
