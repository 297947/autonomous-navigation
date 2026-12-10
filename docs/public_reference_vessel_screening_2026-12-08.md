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


## 9. Additional primary-source evidence found on 2026-12-08

### 9.1 Actual 1,000 DWT sea-cum-river service on the Cua Day–Ninh Binh corridor

A second JICA source provides operational context beyond the VIWA standard-dimension table:

- JICA, OCDI and Japan Port Consultants, *The Study on the Red River Inland Waterway Transport System in the Socialist Republic of Vietnam: Main Report 2 — Long-term Strategy & Master Plan*, final report, March 2003.
- Chapter 19 states that 1,000 DWT sea-cum-river vessels were introduced on IWT Corridor 3 (Cua Day–Ninh Binh) in 2000. The report says they were mainly used to carry coal from Quang Ninh to Ninh Binh via the coastal route. The reported coastal transit time was 17 hours, versus 38–48 hours via the Luoc River route. Dredging at the Cua Day river mouth was identified as necessary for smooth operation.
- Table 19.1.6, sourced to TUCIW (Ninh Binh Port), records the 1,000 DWT class as 73.7 m length, 10.8 m breadth, 3.9 m height, 3.0 m draft, 16.7 km/h speed and 2 × 225 CV power.

Source: https://openjicareport.jica.go.jp/pdf/11718418_02.pdf (Chapter 19, pp. 19-1 to 19-4; Table 19.1.6).

**Interpretation boundary:** this is evidence of an actual operating sea-cum-river vessel class, not a complete ship specification. The source does not identify the ship name, displacement, Lpp, propeller count, shaft arrangement, rudder arrangement, propeller particulars, rudder area or manoeuvring trials. The notation 2 × 225 CV indicates two reported engine power units; it does not prove two propeller shafts.

### 9.2 A separate JICA 1997 standardized cargo-vessel design gives an explicit displacement

The 1997 *Master Plan Study on Coastal Shipping Rehabilitation and Development Project in Vietnam* (JICA study; see also VITRANSS Technical Report No. 8) contains Table 6.3.9, “Principal Dimensions of Standardized Cargo Vessels.” Its 1,000 DWT multi-purpose cargo design is reported as:

| Particular | 1,000 DWT standardized design |
|---|---:|
| LOA | about 69.50 m |
| Lpp | 65.00 m |
| Breadth | 12.00 m |
| Depth | 5.00 m |
| Design draft | 3.20 m |
| Displacement | about 1,800 t |
| Lightship weight | about 800 t |
| DWT | 1,000 t |
| Engine gear power | 980 PS |
| Service speed | 11.0 (unit not stated in this table) |
| Endurance | 2,000 S.M. |

The report says the standardized multi-purpose cargo vessels were selected with shallow draft to enter river ports in the Mekong and Red River deltas and carry packed and break-bulk cargo. Figure 6.3.8 provides a general-arrangement drawing.

Source: https://openjicareport.jica.go.jp/pdf/11352465_05.pdf (Chapter 6, Table 6.3.9 and Figure 6.3.8). VITRANSS Technical Report No. 8 identifies the coastal-shipping master-plan study as the 1997 JICA study: https://openjicareport.jica.go.jp/pdf/11596863.pdf.

**Critical distinction:** this is a separate standardized design, not the same vessel as the 73.7 m Ninh Binh Port sea-cum-river vessel in §9.1. Its approximately 1,800 t displacement must not be assigned to that actual operating vessel. It does, however, demonstrate that a 1,000 DWT Vietnamese multi-purpose cargo design can have a design displacement materially above 1,000 t. Therefore, the 1,000 t displacement target must not be relaxed to “1,000 DWT” without an explicit research-scope decision.

The published general-arrangement drawing is not a substitute for a shafting/propeller/rudder plan. No propeller count, shaft count or rudder geometry has been established from this source.

### 9.3 Target-vessel records: practical acquisition route

The 2003 JICA report attributes the sea-cum-river vessel particulars to TUCIW (Ninh Binh Port). A separate JICA report section describes the Ninh Binh port organization as undertaking coastal and inland-waterway transport and shipbuilding/repair. This makes the Ninh Binh port and local registry chain a more focused request route than a generic request to VIWA alone.

Potential record holders to contact; archival custody and legal succession from the historical TUCIW organization have **not** been confirmed:

1. **Ninh Binh Port Joint Stock Company** — public directory listing: +84 229 387 1212; Hoang Dieu Road, Hoa Lu Ward, Ninh Binh, Vietnam. Ask whether it retains TUCIW-era ship particulars, vessel call records or design/repair files for the 1,000 DWT sea-cum-river class.
2. **Ninh Phuc Ship Repair Joint Stock Company** — public business listing confirms its address at Phuc Thinh Street, Bich Dao Ward, Ninh Binh, Vietnam and shipbuilding/repair activity, but the opened registry record does not show a direct company telephone number. Do not rely on +84 229 387 1213 unless independently confirmed. Ask whether it holds legacy repair, docking, machinery or shafting drawings for the relevant class. https://thuvienphapluat.vn/ma-so-thue/cong-ty-co-phan-sua-chua-tau-ninh-phuc-mst-2700843792.html
3. **Ninh Binh representative of the Port Authority of Inland Waterway Area No. 2** — official contact page lists +84 229 387 4870 and identifies its managed Day River reach (Km 0–94). Ask for historical vessel registration/call records and the competent archive for the Cua Day–Ninh Binh corridor. https://cangvu2.gov.vn/chi-tiet/dai-dien-ninh-binh-190.html
4. **Vietnam Register (VR)** — head office: +84 24 3768 4719 / 4716; vr-id@vr.org.vn. Regional Inspection Office No. 2, Nam Dinh: +84 228 364 8011; cc02@vr.org.vn. Ask which office holds the technical file for the identified ship and whether the design appraisal, survey reports, approved drawings and machinery particulars can be accessed for academic research. https://www.vr.org.vn/en-us/gioi-thieu/Trang/co-cau-to-chuc.aspx?ItemID=67

The Vietnam Register's published procedures explicitly cover ship-design appraisal, ship manuals, registration documents and survey reports. This is the strongest institutional route for verified displacement, approved design particulars and propulsion/rudder configuration; public access to the underlying ship file is not guaranteed.

### 9.4 Yoshimura et al. (2025): publication and data-access clarification

Two related 2025 publications by the same research group must be distinguished:

1. **Ocean Engineering paper:** Yasuo Yoshimura, Mitsuhiro Nakamura, Takuya Taniguchi and Hironori Yasukawa, “Empirical formulas of hydrodynamic parameters for predicting ship maneuvering based on the MMG-model,” *Ocean Engineering*, Vol. 337, Article 121831, 1 October 2025, DOI 10.1016/j.oceaneng.2025.121831. Its abstract describes a captive-test database from more than 30 single-propeller/single-rudder ships. The paper develops empirical estimates from L, B, draft, Cb and trim, then validates predicted manoeuvres against free-running model tests. The source text identifies six validation models (M7, M12, M13, M16, F7 and F9).
2. **J-STAGE paper:** “Practical Maneuvering Prediction Method from the principal particulars of ship,” *Journal of the Japan Society of Naval Architects and Ocean Engineers*, Vol. 41, pp. 21–33, released 31 July 2025, DOI 10.2534/jjasnaoe.41.21. This is a separate article with a related empirical-database approach. Its page reports “Supplementary material (0)”; it should not be treated as the same DOI or the raw 30-ship dataset.

Sources:
- Ocean Engineering article record: https://www.sciencedirect.com/science/article/pii/S0029801825015379
- J-STAGE article: https://www.jstage.jst.go.jp/article/jjasnaoe/41/0/41_21/_article/-char/en

No downloadable raw 30-ship/32-condition coefficient database has been identified. The next step is an author request, not an assumption that the article's database is open. A publicly verifiable Hiroshima University contact for co-author Prof. Hironori Yasukawa is yasukawa@naoe.hiroshima-u.ac.jp: https://www.hiroshima-u.ac.jp/en/tes/news/83019.

Request, at minimum: (i) ship/model particulars and loading conditions; (ii) all non-dimensional MMG hull derivatives and added-mass terms; (iii) propeller/rudder interaction coefficients and their definitions; (iv) regression coefficients, normalizations and applicability bounds; (v) raw or processed captive-test data; (vi) free-running validation time histories; and (vii) permission/conditions for academic reuse.

**Architecture boundary:** the database's documented single-propeller/single-rudder domain does not establish applicability to the Ninh Binh 2 × 225 CV vessel. First obtain the actual shaft and rudder arrangement from the ship's approved drawings.

## 10. Updated evidence-based priority

1. **First target-specific request:** identify the actual 1,000 DWT sea-cum-river ship class recorded by TUCIW/Ninh Binh Port and request its ship name(s), registration number(s), loading-condition displacement/hydrostatics, approved general arrangement, machinery/shafting plan, propeller and rudder drawings, and manoeuvring booklet.
2. **Best technical archive route:** Vietnam Register, with the Ninh Binh port authority and port operator used to identify the vessel and the correct archive/inspection office.
3. **Parallel empirical-method request:** ask Yasukawa and co-authors for the 30-ship/32-condition captive-test database and the precise regression definitions.
4. **Keep the 650 DWT VIWA standard vessel on the candidate list:** it may be closer to the approximately 1,000 t displacement research target than the 1,000 DWT designs, but its actual displacement and propulsion remain unverified.
5. **Do not assign the 1,800 t displacement from the 1997 standardized 1,000 DWT design to any other 1,000 DWT vessel.** Do not create a composite target by combining the 2003 ship's dimensions/power with the 1997 design's displacement or another ship's MMG coefficients.

**Updated conclusion:** the 2003 JICA report gives a real operational sea-river vessel class and a concrete historical data owner (TUCIW/Ninh Binh Port), while the 1997 JICA design provides an explicit displacement benchmark. Neither supplies a complete target MMG dataset. The immediate bottleneck is now specific vessel identification and recovery of its approved technical file, not further generic DWT-to-displacement estimation.


### 9.5 Ninh Binh Historical Archives Center: a concrete archival route to TUCIW and Ninh Phuc shipyard files

The provincial historical-archive catalogue materially strengthens the provenance chain:

- Record **1715/QĐ/TCCB-LĐ**, dated 9 July 1997, is described as the Ministry of Transport decision renaming Ninh Binh Port to the **Inland Waterway Transport and Handling Company** under the Vietnam River Administration.
- JICA's 2003 Chapter 10 independently identifies **TUCIW** as the operator of Ninh Binh Port and Ninh Phuc Port, and says Ninh Binh Port's activities included coastal shipping, inland-waterway transport, shipbuilding and repair.
- The archive catalogue lists the **3242/QĐ-BGTVT** decision of 28 October 2004 approving the upgrade of the Ninh Phuc water-transport vessel repair/newbuilding enterprise, and **736/QĐ-BGTVT** of 22 March 2005 approving an adjusted overall site plan.
- The same catalogue lists a feasibility-study summary for the Ninh Phuc ship-repair/newbuilding enterprise and a **slipway investment layout plan**. Other catalogue entries include the 1995–2000 Ninh Phuc Port feasibility project, a general-layout drawing for port expansion, and 2006–2007 land/project files.

Sources:
- 1997 renaming and 2004–2007 shipyard records: https://luutru.ninhbinh.gov.vn/tllt/mlvb/bao-cao-tinh-hinh-su-dung-dat-va-cap-giay-chung-nhan-quyen-su-dung-dat-cho-cong-ty-van-tai-va-xep-do-duong-thuy-noi-dia-thuoc-phuong-bich-dao-phuong-thanh-binh-thi-xa-ninh-binh-nam-2006-84719.html
- 2007 record catalogue, including 3242/QĐ-BGTVT, 736/QĐ-BGTVT, feasibility-study summary and slipway layout: https://luutru.ninhbinh.gov.vn/tllt/mlvb/ve-viec-de-nghi-bo-sung-chi-phi-hoat-dong-giai-phong-mat-bang-khu-cong-nghiep-ninh-phuc-huyen-yen-khanh-nam-2007-83712.html
- 1999–2008 Ninh Phuc Port land/project records and port-layout drawing: https://luutru.ninhbinh.gov.vn/tllt/mlvb/cong-ty-co-phan-che-tao-cau-va-cac-thiet-bi-phi-tieu-chuan-bi-xin-thue-dat-lam-ben-cang-tai-phuong-bich-dao-thanh-pho-ninh-binh-nam-2008-84988.html
- JICA 2003 Chapter 10 on VIWA, TUCIW and Ninh Binh Port: https://openjicareport.jica.go.jp/pdf/11718400_08.pdf

**Archive contact (official):**
- Ninh Binh Historical Archives Center: ltls.snv@ninhbinh.gov.vn; +84 229 628 2362; 385 Xuan Thanh Road, Hoa Lu Ward, Ninh Binh, Vietnam.
- Reading-room contact: Le Thi Thu Ha, +84 229 628 2363 / +84 941 128 682; haltt.snv@ninhbinh.gov.vn.
- Official contact directory: https://luutru.ninhbinh.gov.vn/pages/danh-ba-dien-thoai-1.html
- Public-use procedure: https://luutru.ninhbinh.gov.vn/tthc/van-thu-va-luu-tru-nha-nuoc/su-dung-tai-lieu-luu-tru-tai-luu-tru-lich-su-cua-nha-nuoc-o-cap-tinh-tren-dia-ban-tinh-ninh-binh-3.html

Recommended archival request:
1. Full file and attachments for 1715/QĐ/TCCB-LĐ (9 July 1997), including the name-change decision and any attached organizational/asset-transfer schedules.
2. Full technical file for 3242/QĐ-BGTVT (28 October 2004) and 736/QĐ-BGTVT (22 March 2005), including the feasibility-study summary, slipway layout, shipyard general arrangement, machinery/equipment lists and any design drawings.
3. Original 1995–2000 Ninh Phuc Port feasibility project and all general-arrangement/site drawings.
4. Records of ships built, repaired or docked at Ninh Phuc from 1997–2008, with vessel names, registry numbers, DWT/displacement, main engines, shafting, propellers and rudders where recorded.
5. Any surviving vessel-specific design approval, as-built drawings, inclining/lightship survey, hydrostatic particulars, stability booklet or manoeuvring booklet.

The archive's published procedure permits individual researchers to request reading or copies, subject to approval. It states ordinary reading requests are generally supplied within one working day and copy/authentication requests within two working days; conditional-access records may take up to seven working days and require additional approval. Technical drawings may therefore be available only after an access review.

**Interpretation boundary:** these catalogue entries prove that relevant institutional and shipyard project records exist in the archive catalogue; they do not prove that the target sea-river ship's hull lines, propeller/rudder drawings or MMG coefficients are among those files. Request the index and attachments first, then decide whether an in-person archive visit is justified.

This is a more specific lead than simply contacting a generic port office: the 1997 name-change record, the 2003 JICA identification of TUCIW, and the 2004–2005 Ninh Phuc shipyard upgrade files form a traceable archival chain. The current legal succession from that historical organization to any present-day company remains to be verified.


**Additional corporate-record lead (checked after the first update):** the public registration page for Ninh Binh Port Joint Stock Company lists its address on Hoang Dieu Road, phone 0229 387 1212, active status and an associated branch at Phuc Thinh named “Công ty TNHH MTV Vận tải và Xếp dỡ đường thủy nội địa - Chi nhánh XN Sửa chữa Phương tiện Thủy Bộ” (branch tax code 2700132397-006). The same page lists Ninh Phuc Ship Repair Joint Stock Company as a separate company represented by the same individual. This is a stronger lead to the historical ship-repair organization, but it does not by itself establish legal succession or archive custody. Source: https://masothue.com/2700132397-cong-ty-co-phan-cang-ninh-binh.


### 9.6 Digital archive catalogue: newly identified underlying technical attachments

The Ninh Binh Historical Archives Center's catalogue search results expose more specific contents of the 2004–2005 Ninh Phuc shipyard-upgrade file than the landing-page summary alone:

- **3242/QĐ-BGTVT**, 28 October 2004: approval of the investment project to upgrade the Ninh Phuc water-transport vessel repair and newbuilding enterprise.
- **736/QĐ-BGTVT**, 22 March 2005: approval of the adjusted overall layout plan for the same upgrade project.
- Listed attachment: “Dự án nghiên cứu khả thi đầu tư nâng cấp xí nghiệp sửa chữa và đóng mới phương tiện vận tải thủy Ninh Phúc. Hạng mục: Triền tàu. Mặt bằng đầu tư giai đoạn I” — feasibility study for upgrading the Ninh Phuc ship-repair/newbuilding enterprise, slipway item, Phase-I investment layout.
- Listed attachment: “Dự án đầu tư nâng cấp xí nghiệp sửa chữa và đóng mới phương tiện vận tải thủy Ninh Phúc. Giai đoạn: Báo cáo nghiên cứu khả thi. Tập: Thuyết minh tóm tắt” — feasibility report, summary explanatory volume. The catalogue attributes this item to Waterway Construction Consultancy Company I (Công ty tư vấn xây dựng công trình thủy I).
- Other listed supporting records include the 1:500 Bich Dao cadastral extract surveyed in 1997, land-lease applications and site-layout plans.

Source: https://luutru.ninhbinh.gov.vn/tllt/mlvb/ve-viec-de-nghi-bo-sung-chi-phi-hoat-dong-giai-phong-mat-bang-khu-cong-nghiep-ninh-phuc-huyen-yen-khanh-nam-2007-83712.html

**Why this matters:** the archive index now identifies an actual slipway investment layout and a feasibility-study report, not merely a generic land-approval record. These may reveal the yard's intended vessel-size envelope, lifting/slipway capacity, construction/repair facilities and machinery. They are still yard-infrastructure documents, not proof of any particular vessel's hull lines or MMG coefficients. Request the complete file, all annexes, drawing sheets, equipment schedules and design criteria.

A second catalogue record for the 1999 Ninh Phuc Port expansion lists:
- **3602/KHĐT**, 25 July 1995: feasibility project for Phase I of Ninh Phuc Port (1995–2000);
- **152/TT-UB**, 25 December 1998: land recovery and lease approval for the inland-waterway transport and handling company to expand Ninh Phuc Port;
- **1024/KHĐT**, 15 December 1998: corresponding application, with attachments including the port general layout (“Tổng mặt bằng cảng”) and land-area schedule.

Source: https://luutru.ninhbinh.gov.vn/tllt/mlvb/ve-viec-cho-cong-ty-van-tai-va-xep-do-duong-thuy-noi-dia-thue-dat-de-mo-rong-cang-ninh-phuc-ninh-binh-nam-1999-82765.html

The 2008 catalogue record additionally lists **327/QLDA** (21 July 2008), a Ninh Phuc Port investment-project implementation document authored by the inland-waterway transport and handling company, and a copy of the 1995 port feasibility approval.

Source: https://luutru.ninhbinh.gov.vn/tllt/mlvb/cong-ty-co-phan-che-tao-cau-va-cac-thiet-bi-phi-tieu-chuan-bi-xin-thue-dat-lam-ben-cang-tai-phuong-bich-dao-thanh-pho-ninh-binh-nam-2008-84988.html

### 9.7 Current Ninh Binh archival holdings and the correct retrieval route

The State Archives portal published the current Ninh Binh Historical Archives Center holdings inventory on 15 October 2026. It reports **138 fonds** covering records from the three former provinces before their consolidation on 1 July 2025.

Relevant inventory entries include:

- Former **Ninh Binh Provincial People's Committee (1992–2015)**: 264.5 shelf-metres; available both at the Center and through its online system.
- Former **Office of the Ninh Binh Provincial People's Committee (1992–2015)**: 53.5 shelf-metres; available both at the Center and online.
- Former **Ninh Binh Department of Transport (2012–2013)**: 4.0 shelf-metres; the published inventory lists direct consultation only.
- Former **Ha Nam Department of Transport (1994–2017)**: 6.1 shelf-metres.
- Former **Nam Dinh Department of Transport (1960–1996)**: 12.5 shelf-metres.

The published 138-fonds list does **not** identify Ninh Binh Port/TUCIW or Ninh Phuc shipyard as a separate fonds. The Ninh Binh Department of Transport fonds begins only in 2012, after the key 1995–2007 project period. Therefore, do not assume that the shipyard's own technical archive has been transferred to the provincial historical archive. The indexed land, port and project decisions appear in the provincial administrative-record catalogue; the full company/shipyard technical file may remain with the successor organization, the Ministry of Transport archive, or another competent custodian.

The inventory assigns records from former Ninh Binh to the Center's main site at 385 Xuan Thanh Road, Hoa Lu Ward. The Nam Dinh branch at 12 Tran Thanh Tong handles records from former Ha Nam Ninh, Nam Ha and Nam Dinh; the Ha Nam branch handles former Ha Nam records. For Ninh Phuc/Ninh Binh port material, start with the **main Ninh Binh site**, not the Nam Dinh branch.

Sources:
- Official 138-fonds inventory (15 October 2026): https://luutru.gov.vn/gioi-thieu-danh-muc-cac-phong-va-suu-tap-luu-tru-bao-quan-tai-luu-tru-lich-su-tinh-ninh-binh.htm
- Online archival search portal: https://dichvucong.luutru.ninhbinh.gov.vn/Tructuyen/timkiemhoso.aspx
- Official contact directory: https://luutru.ninhbinh.gov.vn/pages/danh-ba-dien-thoai-1.html

### 9.8 Current online archival procedure and legal boundary for overseas researchers

The Center's current administrative-procedure page (based on Law No. 33/2024/QH15, Decree No. 113/2025/ND-CP and 2025 Ministry of Home Affairs circulars) states that applications can be filed **online or in person**.

For online access, the applicant must register a reader account and provide:
- full name;
- national identity number or passport number;
- email;
- institution/employer;
- contact telephone number;
- priority category, if applicable.

The published service deadlines are:
- ordinary reading request: up to 1 working day after receipt;
- copy/authentication request: up to 2 working days;
- conditional-access records: up to 7 working days.

These are administrative processing deadlines, not guarantees that a requested file exists, is digitized, is unrestricted, or will be approved. The online portal exposes a search interface and requires login for user operations; it is not an unrestricted anonymous download repository.

Under the 2024 Law on Archives:
- Article 23 recognizes reader access and the issuance of authenticated or unauthenticated copies;
- Article 25 provides access rights for agencies, organizations and individuals, subject to conditional-access categories;
- Article 26 allows use for scientific and historical research and requires correct citation of the archive number, provenance and custodian;
- Article 24(3)(b) assigns the provincial People's Committee chairperson authority over taking provincial historical-archive documents abroad. The precise application of this provision to digital copies delivered electronically to an overseas applicant should be confirmed with the Center before requesting cross-border delivery.

For a foreign-based researcher, the current Ninh Binh procedure explicitly accepts a passport as an identity document and as an online-account identifier. Nevertheless, ask the Center whether any additional approval, institutional letter, Vietnamese-language form or procedure is required for a foreign researcher, and whether authenticated or unauthenticated digital copies can be delivered to an overseas email/account.

Sources:
- Current Ninh Binh archival-service procedure: https://luutru.ninhbinh.gov.vn/tthc/van-thu-va-luu-tru-nha-nuoc/su-dung-tai-lieu-luu-tru-tai-luu-tru-lich-su-cua-nha-nuoc-o-cap-tinh-tren-dia-ban-tinh-ninh-binh-3.html
- Law No. 33/2024/QH15, Articles 23–26: https://english.luatvietnam.vn/hanh-chinh/law-on-archives-2024-no-33-2024-qh15-360813-d1.html
- Decree No. 113/2025/ND-CP: https://vbpl.moj.gov.vn/bonoivu/Pages/vbpq-toanvan.aspx?ItemID=178296
- Current 138-fonds inventory and three archive locations: https://luutru.gov.vn/gioi-thieu-danh-muc-cac-phong-va-suu-tap-luu-tru-bao-quan-tai-luu-tru-lich-su-tinh-ninh-binh.htm

### 9.9 Updated request strategy

Submit one preliminary online catalogue-search/access request to the Ninh Binh Historical Archives Center, explicitly asking staff to identify the fonds, series, file identifiers and current access status for:

1. 3602/KHĐT (25 July 1995), Ninh Phuc Port Phase-I feasibility study (1995–2000), including the full project and port general layout.
2. 1715/QĐ/TCCB-LĐ (9 July 1997), renaming Ninh Binh Port as the inland-waterway transport and handling company, including organizational and asset-transfer appendices.
3. 152/TT-UB (25 December 1998) and 1024/KHĐT (15 December 1998), Ninh Phuc Port expansion and general-layout attachments.
4. 3242/QĐ-BGTVT (28 October 2004) and 736/QĐ-BGTVT (22 March 2005), Ninh Phuc repair/newbuilding enterprise upgrade, feasibility report, slipway plan and equipment schedules.
5. 770/QLDA (1 June 2006), the company's land request for the ship-repair/newbuilding upgrade.
6. 328/QĐ-UBND (1 February 2007), land allocation for the repair/newbuilding enterprise.
7. All Ninh Binh Port/TUCIW files from 1995–2008 containing vessel registers, newbuilding/repair lists, machinery, ship dimensions, vessel calls, loading conditions or shipyard capacity.

Ask the Center to confirm whether the listed records are held under the former Ninh Binh Provincial People's Committee fonds (1992–2015), the Office of the Provincial People's Committee fonds (1992–2015), another fonds, or are only catalogued as copies of Ministry of Transport records. Request a referral to the National Archives Center or Ministry of Transport archive for central-ministry originals.

**Parallel port-operator request:** ask Ninh Binh Port for the vessel-call register and ship particulars for the Cua Day–Ninh Binh sea-river corridor in 2000–2002. JICA's 2003 report states that the 1,000 DWT sea-cum-river class was introduced in 2000, regularly served Ninh Binh, and that Ninh Binh's three ports recorded 899 vessel/barge-train calls in 2001 with an average size of about 650 DWT. A 2001 call register may identify the specific 1,000 DWT vessel(s), which can then be traced by name and registry number through Vietnam Register.

Source for operational context: https://openjicareport.jica.go.jp/pdf/11718400_12.pdf (Ninh Binh port calls) and https://openjicareport.jica.go.jp/pdf/11718418_02.pdf (Chapter 19, sea-river vessel class).

**Research boundary:** the port/shipyard archive route is now much more specific, but it has not yet yielded an identified vessel, hydrostatic displacement, propulsion arrangement or maneuvering trial dataset. Do not create or execute a target-vessel MMG parameter set until those primary technical records are obtained.


### 9.10 Further file-level detail in the 2004–2007 Ninh Phuc shipyard dossier

A more detailed catalogue search on the Center's 2007 record page identifies additional records and attachments:

- **770/QLDA**, 1 June 2006: company request to lease land for the Ninh Phuc ship-repair/newbuilding enterprise upgrade.
- **53/TTr-TNMT**, 22 January 2007: Department of Natural Resources and Environment submission concerning land recovery/allocation for the same upgrade.
- **328/QĐ-UBND**, 1 February 2007: provincial decision to recover and lease land to the inland-waterway transport/handling company for the ship-repair/newbuilding enterprise upgrade.
- **66/UB-VP4**, 28 January 2005: provincial office document arranging land for the inland-waterway transport/handling company and Water Transport Company No. 2 at Bich Dao; a location diagram is listed.
- **3242/QĐ-BGTVT** and **736/QĐ-BGTVT** are accompanied by the Phase-I slipway investment layout and feasibility-study summary described in §9.6.
- A 1:500 Bich Dao cadastral map surveyed in 1997 is also listed.

Source: https://luutru.ninhbinh.gov.vn/tllt/mlvb/ve-viec-de-nghi-bo-sung-chi-phi-hoat-dong-giai-phong-mat-bang-khu-cong-nghiep-ninh-phuc-huyen-yen-khanh-nam-2007-83712.html

A separate 2008 Ninh Phuc Port catalogue record lists **327/QLDA**, 21 July 2008, authored by the inland-waterway transport and handling company, concerning implementation of the Ninh Phuc Port investment project. It also lists the 1995 Phase-I port feasibility approval and a 2004 provincial document concerning repair and renovation of the port operating building.

Source: https://luutru.ninhbinh.gov.vn/tllt/mlvb/cong-ty-co-phan-che-tao-cau-va-cac-thiet-bi-phi-tieu-chuan-bi-xin-thue-dat-lam-ben-cang-tai-phuong-bich-dao-thanh-pho-ninh-binh-nam-2008-84988.html

**Acquisition implication:** request the full 2004–2005 feasibility-study file and every drawing sheet/appendix, not just the approval decisions. In particular, ask whether the slipway plan states maximum vessel length, beam, displacement or lifting capacity. Those values would characterize the shipyard's capability envelope, not the particulars of any specific vessel built there.


## 11. Public MMG data audit (2026-12-08): application scope reduced

A separate audit was added at `docs/publicly_available_mmg_data_inventory_2026-12-08.md`. It changes the data-acquisition strategy:

- **No request needed:** Kołodziej & Hoffmann (2024) open-access cargo-ship MMG tables (Tables 1, 3, 4 and 5); Kulbiej (2021) N7 published parameter tables and trial indices; JICA/VIWA public reports; and the S1–S20 subset of the Yoshimura empirical database reproduced in Guzelbulut (2025), JMSE 13(3), 496.
- **Yoshimura correction:** the open MDPI paper states the underlying database has 32 hydrodynamic behaviours from 30 ships. Its Table 1 publishes 20 selected hydrodynamic-characteristic entries (S1–S20), excluding fishing/ferry vessels, ships with trim and twin-propeller ships. These entries include non-dimensional particulars, 16 hull-derivative combinations and rudder/hull interaction coefficients. They are anonymized and do not provide absolute dimensions/displacement, full mass/propeller data or raw PMM files. Thus, request only the full 30/32 archive, ship metadata and raw captive-test data if those are needed; do not request the already-published subset.
- **SIMMAN 2020:** raw captive/free-running benchmark files are held on an FTP server. Access is by Interested Persons Form and credentials, not a paper-author data request. This is benchmark-model data for KVLCC2/KCS/ONRT, not a target cargo ship.
- **N7 correction:** the published parameter table is public. Contact Kulbiej only for unresolved source/equation clarifications and original NMEA/CSV trial time histories.
- **Optional sea-river paper:** Wu et al. (2024), 120 TEU sea-river container MMG model with turning/Z-shaped model tests, is relevant but the full chapter was not found as open access. Obtain full text before deciding whether to request data.
- **Target-vessel records:** a specific ship identity, approved loading-condition hydrostatics, propulsion/rudder drawings and raw trials remain absent. These are the only high-priority target-specific applications.

The public papers provide enough material to begin an independent cargo-MMG reproduction and a public derivative-prior analysis without waiting for external replies. They do not establish the target vessel's physical validity.


## 12. Expanded Nelton M1102 public reference dataset (2026-12-09)

The public 2024 PhD thesis by Radosław Kołodziej has now been located. It identifies the Nelton cargo model as M1102 and supplies the CP401 propeller open-water KT/KQ polynomial, model displacement volume, propeller/rudder positions, a complete CFD-derived Table 35 parameter set and independent free-running model-test comparisons in Table 36.

This makes M1102 a stronger **public cargo-ship MMG reproduction benchmark** than the 2024 journal paper alone. It is not a target-vessel match: its full-scale Lpp is about 155 m, and the thesis does not establish its displacement as approximately 1,000 t.

Detailed records:
- `docs/nelton_m1102_phd_thesis_audit.md`
- `data/reference_vessels/nelton_m1102_phd_2024/parameter_audit.yaml`
- `src/shipnav/ship_model/nelton_m1102_reference.py`

The journal paper's PMM-derived set and the thesis's CFD-based Table 35 set are separate versions. Do not merge them. The thesis's Table 35 resistance sign still needs explicit branch testing against Table 36. The thesis includes free-running model-test summary indices and plotted histories, but no public raw CSV/NMEA file was identified.

**Acquisition decision:** no broad author request is needed for the M1102 parameter tables or CP401 open-water curve. Prioritize reproducing the thesis Table 35/36 benchmark before sending any author query.


## 13. M1102 Table 35/36 reproduction result

The independent M1102 MMG model now has a close numerical reproduction candidate for the thesis's 35-degree turning circles and 10/10, 20/20 zig-zag tests. The best explicit branch uses the Figure 13 coordinate-consistent drift sign, physical drag sign, 11.6 deg/s rudder rate, 9.3 rps propeller rate and RK4 dt=0.01 s.

The maximum absolute relative error is 3.23% across the 35-degree turning indices and 1.20% across the zig-zag timing/overshoot indices. OSA is calculated as the peak heading beyond the commanded zig-zag heading, not as the absolute peak heading.

This is a close independent reproduction, not a bit-for-bit recreation of the unavailable original Simulink program. The source's drift-angle sign and rudder-rate scale ambiguities remain open for author confirmation. M1102 remains a model-scale deep-water reference, not the approximately 1,000 t inland/coastal thesis target.

Result summary: `results/nelton_m1102_table36_reproduction_summary.json`.


## 14. Reference-vessel decision for the approximately 1,000 t displacement target

The M1102 Table 35/36 reproduction is now close enough to serve as a validated solver benchmark. It should not be mistaken for the target vessel: scaling its published 1.362 m³ model displacement by 25³ gives about 21,281 m³ full-scale displacement, or approximately 21,812 t at 1,025 kg/m³. Its Lpp is about 155.4 m.

For the target's approximately 1,000 t **displacement** (not deadweight), the best size-matched public full-scale reference identified so far is **Nawigator XXI**:
- displacement volume: 1,126 m³;
- derived mass at an explicitly assumed 1,025 kg/m³: about 1,154 t, 15.4% above the target;
- Lpp: unresolved 54.13 m versus 56.85 m source conflict;
- B: 10.50 m; draft about 3.14–3.20 m; Cb 0.623;
- single controllable-pitch propeller and Becker rudder;
- full-scale turning and modified zig-zag trial indices, plus 16 hull derivatives estimated from sea-trial data.

Nawigator XXI is a research/training vessel rather than an ordinary cargo ship, and its trial data are deep-water Baltic data. It is nevertheless much closer to the target in displacement and principal dimensions than M1102. Its public source ledger and unresolved items remain at:
- `data/reference_vessels/nawigator_xxi_n7/parameter_audit.yaml`
- `docs/nawigator_xxi_n7_shipmmg_mapping.md`

A 2024 inland pusher-barge study ([DOI 10.1080/17445302.2024.2358284](https://doi.org/10.1080/17445302.2024.2358284)) provides a separate confined/shallow-water method reference with free-running tests at several depth ratios, but its pusher-barge train is about 2,141 m³ displacement volume and has different propulsion/steering architecture. Do not transplant its coefficients into a single-screw cargo vessel.

### Recommended reference architecture

| Role | Reference | Why |
|---|---|---|
| Primary size / full-scale manoeuvring reference | Nawigator XXI | About 1,154 t derived displacement, Lpp about 54–57 m, published full-scale sea-trial-derived derivatives |
| Independent cargo-ship MMG solver benchmark | Nelton M1102 | Public CP401 open-water curve, full Table 35 parameter set and close Table 36 reproduction |
| Inland shallow-water method reference | 2024 pusher-barge study | Free-running tests at multiple depth ratios; not a single cargo vessel |

**Selection decision:** use N7 as the closest public size-scale reference for the approximately 1,000 t target, and retain M1102 as the independently reproduced cargo-ship MMG benchmark. Keep both parameter sets separate. There is still no verified public, exact 1,000 t general-cargo vessel dataset with complete raw MMG inputs and downloadable free-running time histories.

Before constructing an executable N7 configuration, resolve the Lpp conflict, R0 sign, missing negative-branch wake coefficient, propeller position/CPP operating point and the mismatch between the N7 wake law and stock ShipMMG. Do not substitute stock ShipMMG wake equations and call the result an exact N7 reproduction.


## 15. JICA near-1,000 DWT cargo operating references (2026-12-10)

A deeper extraction of the original JICA Chapter 19 tables identified speed and installed-power values in addition to the previously recorded dimensions.

- **MINH TUAN 02**, JICA Table 19.1.7 row 20: 1,002 DWT, 53.75 × 8.59 m, draft 3.80 m, 9.2 kn, 408 CV (about 300.08 kW), built 1998. A public identity record links the former name MINH TUAN 02 to **TRUNG NGHIA 02**, IMO 8954178, a Vietnamese general cargo ship. [Identity cross-reference](https://www.aisfriends.com/vessels/TRUNG-NGHIA-02/8954178/1).
- **Ninh Binh Port sea-cum-river 1,000 DWT example**, JICA Table 19.1.6: 73.7 × 10.8 m, draft 3.0 m, 16.7 km/h (about 9.02 kn), two engines of 225 CV each (about 330.97 kW total).
- **QUOC VIET 09**, JICA Table 19.1.7 row 16: 993 DWT, 8.8 kn, 428 CV (about 314.79 kW).
- **QUANG VINH 07**, JICA Table 19.1.7 row 21: 1,046 DWT, 10.0 kn, 408 CV (about 300.08 kW).

The selected public examples define a contextual operating reference span of 8.8–10.0 kn and about 300–331 kW. They are DWT-scale reference ships, not the 1,000 t displacement target. MINH TUAN 02's 1,002 DWT makes it physically impossible for that same vessel to have a 1,000 t displacement mass. JICA's two-engine notation does not establish shaft or propeller count.

The machine-readable records and DWT feasibility gate are stored in:
- `data/reference_vessels/target_cargo_1000t_design_basis/design_envelope.yaml`
- `scripts/build_target_vessel_design_envelope.py`
- `docs/target_cargo_1000t_design_basis.md`

The observed speed points and second near-1,000 DWT engine-power band are now incorporated into the conditional Holtrop/B-series single-screw powering envelope. They remain contextual comparisons, not target requirements.
