# Publicly available MMG and ship-manoeuvring data inventory

**Audit date:** 2026-12-08  
**Research target:** approximately 1,000 t displacement ordinary cargo / multipurpose / sea-river vessel, inland and coastal operation.  
**Target propulsion architecture:** unresolved.  
**Status:** literature and data-access audit; no target-vessel parameters are populated by this document.

## 1. Executive decision

**Not every source requires an application.** Several useful MMG parameter tables, full papers, benchmark geometries and manoeuvring datasets are already publicly accessible.

However, no source identified in this audit provides a single, fully downloadable dataset that simultaneously contains:
- a cargo/sea-river ship close to 1,000 t **displacement**;
- verified loading-condition hydrostatics and mass properties;
- the actual propulsion/rudder architecture;
- a complete standard-MMG parameter set;
- raw PMM/CMT force and moment records; and
- independent free-running or full-scale turning/zig-zag time histories.

The acquisition strategy should therefore be split into:
1. use all public papers and tables immediately;
2. use SIMMAN's free data-access registration for raw benchmark tests where needed;
3. make only targeted requests for information that is genuinely absent, especially the target vessel's identity, approved drawings, hydrostatics and full-scale trials.

Do not combine parameters from different ships into a synthetic target-vessel model.

## 2. Publicly accessible sources — no author application required

### 2.1 Kołodziej & Hoffmann (2024): cargo-ship standard-MMG parameter and validation reference

**Paper:** Radosław Kołodziej and Paweł Hoffmann, “Determination of Propeller-Rudder-Hull Interaction Coefficients in Ship Manoeuvring Prediction,” *Polish Maritime Research*, 31(3), 15–24 (2024), DOI 10.2478/pomr-2024-0032.

Links:
- Journal article: https://doi.org/10.2478/pomr-2024-0032
- Full-text record and PDF: https://www.researchgate.net/publication/384255649_Determination_of_Propeller-Rudder-Hull_Interaction_Coefficients_in_Ship_Manoeuvring_Prediction
- Publisher article/download page: https://reference-global.com/article/10.2478/pomr-2024-0032

The article is open access under CC BY 4.0. The test ship is a Nelton-designed container-type cargo ship, single propeller/single rudder, model scale 1:25, NACA 0020 rudder.

Published particulars (Table 1):
- Lpp 155.4 m; waterline breadth 26.6 m; draft 8.1 m; Cb 0.64;
- xG from midship -1.5 m; kyy/Lpp 0.25;
- propeller diameter 5.8 m; rudder projected movable area 25 m²; rudder height 5.8 m; rudder rate 11.6°/s.

Published parameter/validation content:
- Table 3: rudder-hull and propeller-rudder-hull interaction coefficients, with model-test, numerical and regression estimates.
- Table 4: resistance term, hull derivatives, effective wake/thrust deduction, and added-mass/inertia terms used in the manoeuvring simulations.
- Table 5 and Figs. 14–15: 35° turning and 10°/10° zig-zag results, including manoeuvring indices for model-test, numerical and regression parameter sets.
- PMM captive tests include rudder-force tests at several rudder angles and propeller loads, oblique towing, hull/rudder forces and propeller thrust measurements.

**What is public:** the published model particulars, principal MMG simulation parameter tables, interaction-coefficient comparisons and manoeuvring-index results.

**What was not found as a separate downloadable dataset:** raw PMM force/moment time histories in CSV, a machine-readable raw propeller open-water KT(J) dataset, or a complete supplementary parameter archive. The article states that model resistance, self-propulsion and propeller open-water tests were performed, but the existence of those tests should not be mistaken for a downloadable raw dataset.

**Use:** best immediate independent standard-MMG cargo-ship replication benchmark in the current screening. It is much larger than the target, so no coefficients should be transferred as target parameters.

### 2.2 Nawigator XXI N7 (Kulbiej, 2021): public full-scale standard-MMG reference

Paper: “Full Sea Trial Based Estimation of Hydrodynamic Derivatives of a Research Vessel,” *European Research Studies Journal*, 2021, DOI 10.35808/ersj/2731.

Links:
- Article page: https://ersj.eu/journal/2731
- Downloadable PDF: https://ersj.eu/journal/2731/download/Full%2BSea%2BTrial%2BBased%2BEstimation%2Bof%2BHydrodynamic%2BDerivatives%2Bof%2Ba%2BResearch%2BVessel.pdf

**What is public:** N7's reported MMG derivatives, interaction parameters, ship particulars and full-scale manoeuvring indices/plots. The parameter set is available in the paper; no application is required merely to obtain the published tables.

**What remains unavailable or unresolved:** raw Navdec NMEA/CSV time histories have not been found as a public download. The Lpp, P/D, R0 sign, negative-branch wake C2 and CPP pitch-setting discrepancies documented in docs/nawigator_xxi_n7_reference_audit.md still require author clarification if exact reproduction is pursued.

**Use:** deep-water, full-scale, trial-tuned MMG literature reproduction. N7 is a research vessel, not the ordinary cargo target. Contact the author only for source-conflict clarification and original time histories, not for the already-published parameter table.

### 2.3 Yoshimura database subset reproduced in an open-access 2025 paper

Paper: Cem Guzelbulut, “Identification of Ship Maneuvering Behavior Using Singular Value Decomposition-Based Hydrodynamic Variations,” *Journal of Marine Science and Engineering*, 13(3), 496 (2025).

Link: https://www.mdpi.com/2077-1312/13/3/496

The paper states that the underlying MMG database contains 32 hydrodynamic behaviours from 30 ships, including tankers, bulk carriers, containerships, PCCs and fishing vessels. For its own analysis, it uses **20 selected hydrodynamic-characteristic entries (S1–S20)**, excluding fishing vessels/ferries, ships with trim and twin-propeller ships.

Table 1 publicly reports:
- non-dimensional principal-particular ratios (L/B, B/d, Cb, xG/L, Dp/d, rudder-area ratio and Dp/H);
- 16 hull-derivative combinations;
- rudder/hull interaction coefficients including 1-tR, aH, xH', epsilon, kx, gammaR+/- and lR'.

The article's data availability statement says the data are contained within the article.

**Important limits:** S1–S20 are anonymized, selected entries, not the full 30-ship/32-condition archive. The table does not provide ship names, absolute L/B/dimensions, displacement, complete mass properties, standalone added-mass values for all ships, raw PMM records or full propeller open-water curves. Some entries combine derivatives with added-mass terms (for example X'βr - m'y and Y'r - m'x). It is therefore a valuable public prior/benchmark table, not a complete executable target-vessel MMG dataset.

**Application decision:** no request is needed to read or extract Table 1. Contact Yoshimura/Yasukawa only if the full 30-ship/32-condition database, ship identities/absolute particulars, raw captive-test measurements, omitted records or reuse permissions beyond the published article are required.

Related later publication:
- Yoshimura, Nakamura, Taniguchi & Yasukawa, “Empirical formulas of hydrodynamic parameters for predicting ship maneuvering based on the MMG-model,” *Ocean Engineering* 337, Article 121831 (2025), DOI 10.1016/j.oceaneng.2025.121831.
- https://www.sciencedirect.com/science/article/pii/S0029801825015379

### 2.4 SIMMAN 2020: raw captive/free-running benchmark data via free registration

Links:
- FTP access instructions: https://simman2020.kr/contents/FTP.php
- Test instructions: https://simman2020.kr/contents/instruction_summary.php
- KVLCC2 geometry and propeller data: https://simman2020.kr/contents/KVLCC2.php
- KCS geometry and propeller data: https://simman2020.kr/contents/KCS.php

Target hulls: KVLCC2 tanker, KCS container ship and ONR Tumblehome (ONRT). The workshop includes deep-water and shallow-water captive tests, free-running tests and selected wave cases. Geometry, rudder/propeller definitions and some propeller open-water data are publicly listed.

The raw model-test files are held on an FTP server. Access requires the Interested Persons Form to be emailed to simman2019host@gmail.com; credentials and instructions are then supplied. This is a free benchmark-data access registration, not an application to a paper author.

**Use:** independent validation of force/derivative identification and manoeuvring simulation. These are model-scale benchmark hulls, not a 1,000 t full-scale cargo vessel. KVLCC2 and KCS are not target-vessel substitutes.

### 2.5 JICA / VIWA public vessel particulars

The following reports are directly downloadable:
- JICA, *Future Vessel Size of the IWT Fleet*, Chapter 19: https://openjicareport.jica.go.jp/pdf/11718418_02.pdf
- JICA coastal shipping standard-vessel study, Chapter 6: https://openjicareport.jica.go.jp/pdf/11352465_05.pdf

They provide sea-river vessel dimensions, DWT classes and historical operational context. The 1997 standardized 1,000 DWT multi-purpose cargo design reports displacement about 1,800 t, but it is a standardized design and must not be confused with the actual 1,000 DWT sea-river vessel recorded by TUCIW/Ninh Binh Port in the 2003 report.

**Use:** public geometry, service envelope and displacement distinctions. No MMG derivatives, PMM records or manoeuvring time histories are supplied.

## 3. Open papers that provide partial inland-vessel evidence, not a full standard-MMG set

### 3.1 Yang & el Moctar (2025): Rhine inland carrier full-scale trials

Paper: “A four-quadrant model for ship maneuvering in forward and backward motions,” *Applied Ocean Research* 164, 104779 (2025), DOI 10.1016/j.apor.2025.104779.

Links:
- https://www.sciencedirect.com/science/article/pii/S0141118725003657
- https://doi.org/10.1016/j.apor.2025.104779

The open-access paper uses a real single-screw/twin-rudder Rhine inland bulk carrier, RANS-based captive-model coefficients and full-scale GNSS/IMU/rudder-feedback trials. It reports acceleration/stopping, turning and zig-zag validation.

**Limit:** it is an extended Abkowitz four-quadrant model, not standard MMG. The article provides published model/validation information, but no downloadable raw full-scale CSV time-history package was identified.

**Use:** inland full-scale actuator, propulsion, trial-design and validation methodology, not a standard-MMG parameter set.

### 3.2 Islam & Rahaman (2024): Bangladesh 3,000 DWT inland bulk carrier

Paper: “Power Prediction and Manoeuvring Study for an Inland Class Vessel,” *Journal of Marine Science and Engineering* 12(1), 129 (2024).

Link: https://www.mdpi.com/2077-1312/12/1/129

The paper is open access and studies an 82 m, 3,000 DWT inland bulk carrier with twin propellers and two 600 kW engines. It publishes CFD-derived resistance and selected PMM-related manoeuvring coefficients.

Its Data Availability Statement says the data generated within the study are presented in the paper, but ship-design and sea-trial data are not publicly available.

**Limit:** partial CFD coefficients, not a complete standard-MMG model or raw full-scale trial dataset. The vessel is 3,000 DWT and its twin-propeller architecture cannot be transferred to the unresolved target architecture.

### 3.3 Liu et al. (2017): Yangtze inland TPTR empirical model

Paper: “An integrated empirical manoeuvring model for inland vessels,” *Ocean Engineering* 137, 287–308, DOI 10.1016/j.oceaneng.2017.04.008.

Public abstract/record: https://repository.tudelft.nl/record/uuid:7dd0693c-5233-46e0-b1c4-03da0e2ca24c

The public abstract describes two Yangtze benchmark inland vessels: a 6,700 t TPTR bulk carrier and a 3,500 t TPTR tanker, with model-scale free-running turning/zig-zag validation. The paper develops an integrated empirical inland model and rudder-force method, not a ready-to-use standard-MMG parameter file for the target.

**Limit:** only the abstract/metadata were confirmed openly accessible in this audit; full coefficient and experimental details should be checked through institutional access before treating the source as an available dataset.

### 3.4 120 TEU sea-river intermodal container (2024): relevant study, but full text is not openly downloadable

Paper: Junjun Wu et al., “The Assessment of the Maneuverability and the Navigability of 120TEU Sea-River Intermodal Container,” Springer, DOI 10.1007/978-981-97-3682-9_56.

Links:
- https://doi.org/10.1007/978-981-97-3682-9_56
- TRID record: https://trid.trb.org/View/2579290

The public abstract states that the authors built an MMG model for a fully loaded 120 TEU sea-river container ship and carried out model turning-circle and Z-shaped steering tests.

**Limit:** the chapter is not confirmed as open access; ResearchGate lists no full text and offers an author request. Principal particulars, displacement, propulsion arrangement and raw trial data must be checked in the full chapter before judging target similarity.

**Use:** a focused full-text request may be worthwhile because the vessel type is directly relevant. It should not be confused with an already-public parameter dataset.

## 4. What genuinely requires an application

| Missing item | Application needed? | Recommended recipient/action |
|---|---|---|
| Nelton 2024 published MMG tables | No | Download/use article |
| N7 published parameter tables | No | Download/use article |
| N7 raw NMEA/CSV and source-conflict clarification | Yes | Kulbiej, narrowly scoped request |
| Yoshimura S1–S20 published table | No | Extract from open MDPI article |
| Full Yoshimura 30-ship/32-condition data and raw PMM files | Yes | Yasukawa/Yoshimura |
| SIMMAN raw captive/free-running model tests | Registration only | Interested Persons Form; obtain FTP credentials |
| JICA/VIWA public dimensions and standard-design displacement | No | Download JICA PDFs |
| Actual TUCIW/Ninh Binh vessel name and call register | Likely | Ninh Binh Port/competent port authority |
| Actual target ship's hydrostatics, approved drawings and trials | Yes, unless a named ship's files are already publicly released | Vietnam Register and verified owner/yard/archive |
| Ninh Binh historical port/shipyard project files | Yes, if not already accessible through catalogue | Ninh Binh Historical Archives Center |
| 120 TEU sea-river MMG chapter | Full-text access required | Library or corresponding author |

## 5. Revised application priority

Do **not** send every prepared request immediately.

Recommended order:

1. **No application:** download and audit the Nelton 2024 article, N7 2021 article, MDPI S1–S20 table and JICA reports. These are already public.
2. **Free data registration:** obtain SIMMAN 2020 FTP access only if additional raw captive/free-running benchmark data are needed beyond the existing KVLCC2 project evidence.
3. **One targeted academic request:** ask Yasukawa/Yoshimura only for the missing full 30/32-condition archive, absolute vessel metadata and raw PMM data; acknowledge that the S1–S20 subset is already public.
4. **Optional sea-river chapter request:** obtain the 120 TEU chapter's full text first, then decide whether its ship particulars and propulsion architecture are relevant.
5. **Target-specific archival request:** pursue Ninh Binh/Vietnam Register records when the research needs an actual identified 1,000 t displacement vessel and its approved technical file.

## 6. Engineering boundary

The public references can support:
- an independent standard-MMG cargo-ship reproduction benchmark;
- a public empirical-prior table for hull derivatives and interaction coefficients;
- independent KVLCC2/KCS/ONRT model-test validation;
- inland full-scale trial methodology and multi-propeller/rudder model comparisons.

They do **not** yet support a physically validated MMG model of the thesis target vessel.

Keep the target-vessel YAML null-valued until a specific vessel, loading condition, displacement, propulsion/rudder arrangement and independent manoeuvring evidence are source-backed. Do not transfer the 1,800 t displacement from the 1997 standardized 1,000 DWT design to the separate 2003 TUCIW sea-river vessel.


### 2.6 Companion public PhD thesis for the Nelton M1102 model: expanded parameters and free-running validation

A major companion source was identified on 2026-12-09:

Radosław Kołodziej, Gdańsk University of Technology, 2024, *Prediction of maneuvering performance of single propeller ships of any type of geometry at an early design stage with the use of numerical methods.*

Full PDF:
https://cdn.files.pg.edu.pl/main/BIP/Doktoraty/Rady%20dyscyplin%20naukowych/In%C5%BCynieria%20mechaniczna/Rados%C5%82aw%20Ko%C5%82odziej/Rozprawa%20doktorska.pdf

The thesis identifies the Nelton cargo vessel as model **M1102** and publishes data not included in the 2024 journal paper:
- Table 1: Lpp 6.217 m, B 1.064 m, draft 0.324 m, displacement volume 1.362 m³, Cb 0.636, xG -0.057 m, kzz/Lpp 0.25, xP/Lpp -0.491, xR/Lpp -0.5, resistance 40.7 N, propeller rate 9.3 rps, tP 0.211, wP0 0.279, rudder rate 2.32 deg/s.
- Appendix 1 Figure 110: CP401, four-bladed left-handed controllable-pitch propeller, D=0.2331 m, P/D0.7=0.960, open-water KT and KQ fourth-order polynomial coefficients.
- Tables 17–23: PMM and numerical captive-test force data and hull/propeller/rudder interaction information.
- Table 35: the final CFD-derived manoeuvring parameter set, including xP, xR, lR, kappa, corrected gammaR+/- and 16 hull derivatives.
- Table 36: independent free-running model-test versus numerical prediction indices for 35-degree turning, 10/10 and 20/20 zig-zag.

The thesis reports free-running tests on Lake Isag, with water depth approximately 10 times model draft, wind no greater than 2 m/s, 10 Hz acquisition, position accuracy ±0.2 m and heading/yaw-rate accuracy ±2.5%. It provides plots and summary indices, not a separate raw CSV/NMEA download.

The author declaration on the opening page permits free use of the thesis for scientific or didactic purposes. This is not a blanket CC BY licence for unrestricted republication of the complete thesis.

**Important parameter-version boundary:** the thesis Table 35 CFD prediction set differs from the 2024 journal paper's Table 3/Table 4 values. For example, tP/wP0 are 0.211/0.279 in the thesis Table 35 versus 0.255/0.367 in the journal article. Do not merge the parameter versions. Use the thesis Table 35 set to reproduce the thesis Table 36 numerical predictions.

**Remaining issue:** the thesis Table 35 reports R0'=-0.0149, while its printed hull-force equation subtracts R0'. Table 1 reports a positive physical resistance magnitude of 40.7 N. Implement both explicitly consistent sign branches and compare against Table 36; do not silently apply the table sign and equation sign together.

Detailed audit and transcribed ledger:
- `docs/nelton_m1102_phd_thesis_audit.md`
- `data/reference_vessels/nelton_m1102_phd_2024/parameter_audit.yaml`

**Acquisition decision:** no broad author request is needed to obtain the published M1102 parameter set or CP401 open-water coefficients. A narrow author query is only justified for the R0 sign convention, original Simulink source and raw free-running time histories.


### 2.7 M1102 Table 35/36 reproduction result (2026-12-09)

The independent M1102 reference implementation now reproduces the thesis's published manoeuvring indices closely under one explicit interpretation:
- drift angle: Figure 13 coordinate-consistent branch;
- resistance: physical negative zero-drift hull resistance;
- rudder rate: 11.6 deg/s as stated in Section 6.3;
- propeller rate: 9.3 rps;
- RK4 timestep: 0.01 s.

Across the 35-degree starboard/port turning indices, the maximum absolute relative error is 3.23%. Across the 10/10 and 20/20 zig-zag overshoot and timing indices, the maximum absolute relative error is 1.20%.

The OSA calculation was corrected to use peak heading minus the commanded 10- or 20-degree zig-zag heading. The best branch is not a bit-for-bit Simulink replication: the thesis still contains an unresolved drift-angle sign inconsistency and a rudder-rate scale ambiguity (Table 1: 11.6 full-scale / 2.32 model-scale; Section 6.3 states 11.6).

Durable branch comparison:
- `results/nelton_m1102_table36_reproduction_summary.json`
- `docs/nelton_m1102_phd_thesis_audit.md`
- `scripts/run_nelton_m1102_reference_validation.py`

The model remains a 1:25 deep-water reference benchmark and is not the approximately 1,000 t target vessel or an inland shallow-water validation model.


### 2.8 Size-match decision for the approximately 1,000 t displacement target

The M1102 benchmark has now been independently reproduced closely against its thesis Table 36, but it is a large container cargo ship: its 1:25 model displacement volume of 1.362 m³ corresponds to about 21,281 m³ full scale, or about 21,812 t at 1,025 kg/m³. It is therefore a solver/ cargo-hull benchmark, not a size match.

**Nawigator XXI is the closest public full-scale reference by displacement and principal dimensions found so far**:
- displacement volume 1,126 m³; derived mass about 1,154 t at the explicit 1,025 kg/m³ assumption;
- Lpp conflict 54.13 / 56.85 m; B 10.50 m; draft about 3.14–3.20 m; Cb 0.623;
- 16 full-scale sea-trial-estimated hull derivatives and published turning / modified zig-zag indices;
- single CPP and Becker rudder.

N7 is a research/training vessel, not an ordinary cargo ship, and its trials are deep-water Baltic trials. Its parameter ledger is intentionally non-executable while the Lpp, resistance sign, negative-branch wake coefficient, CPP operating point and stock-backend equation differences remain unresolved.

A 2024 inland pusher-barge study ([DOI 10.1080/17445302.2024.2358284](https://doi.org/10.1080/17445302.2024.2358284)) supplies a separate shallow-water method benchmark with free-running tests at multiple depth ratios. The full pusher-barge train displacement volume is about 2,141 m³ and its propulsion/steering arrangement differs from a single-screw cargo vessel.

**Recommended roles:** N7 for target size and full-scale manoeuvring reference; M1102 for the independently reproduced cargo-ship MMG solver benchmark; pusher-barge study for confined/shallow-water methodology only. Do not mix their hydrodynamic coefficients.


### 2.9 Public speed/power data for near-1,000 DWT sea and sea-river cargo references

JICA Chapter 19 Tables 19.1.6–19.1.7 provide useful operating references:
- MINH TUAN 02 (later TRUNG NGHIA 02, IMO 8954178): 1,002 DWT, 9.2 kn, 408 CV, L=53.75 m, B=8.59 m, draft=3.80 m.
- Ninh Binh Port 1,000 DWT sea-river vessel: 9.02 kn, two 225 CV engines, L=73.7 m, B=10.8 m, draft=3.0 m.
- QUOC VIET 09: 993 DWT, 8.8 kn, 428 CV.
- QUANG VINH 07: 1,046 DWT, 10 kn, 408 CV.

The selected points provide a contextual 8.8–10.0 kn and 300–331 kW operating range. They do not identify target displacement, propeller count or propulsion architecture. The MINH TUAN 02 record is specifically not a 1,000 t displacement vessel because its DWT already exceeds 1,000 t.

These data are now integrated into the target's conditional Holtrop-Mennen/B-series powering envelope as observed speed points and a second installed-power comparison band. The target's own engine and speed remain unknown.
