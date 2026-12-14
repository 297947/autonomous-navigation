# Target cargo propeller open-water design envelope

**Status:** 45 preliminary fixed-pitch B-series candidates generated. No target propeller or propulsion architecture has been selected.

## 1. Why the propeller model is now available

The public MMG prior package already contains a geometry-conditioned prior for (D_P/d) from the nearest Yoshimura S1-S20 cases. For the provisional target geometry (draft 3.0 m), the eight nearest cases give:

- weighted mean (D_P/d=0.48539);
- neighbour minimum (D_P/d=0.412);
- neighbour maximum (D_P/d=0.527).

This yields a preliminary propeller-diameter prior:
- central (D_P=1.456) m;
- empirical neighbour range 1.236–1.581 m.

This is an empirical ratio prior from anonymized merchant-ship cases, not a measured target propeller diameter. It does not establish the shaft aperture, tip clearance, number of propellers or rudder arrangement.

## 2. Open-water coefficient source

The model implements the 39-term (K_T) and 47-term (K_Q) multivariate polynomials of:

Oosterveld, M.W.C. & van Oossanen, P. (1975), “Further computer-analyzed data of the Wageningen B-screw series,” *International Shipbuilding Progress*, 22(251), 251–262. DOI: https://doi.org/10.3233/ISP-1975-2225102.

The coefficient transcription is based on the public `WageningData.txt` file distributed with the Marine Systems Simulator:
https://github.com/cybergalactic/MSS/blob/master/LIBRARY/modeling/utiles/WageningData.txt

The published regression reference Reynolds number is (R_n=2\times10^6). The implementation preserves the original exponents and coefficients and evaluates:

[
K_T=\sum C^T_{s,t,u,v}J^s(P/D)^t(A_E/A_0)^u Z^v
]

[
K_Q=\sum C^Q_{s,t,u,v}J^s(P/D)^t(A_E/A_0)^u Z^v
]

The supported family bounds are:
- blade count (2\le Z\le7);
- expanded area ratio (0.30\le A_E/A_0\le1.05);
- pitch ratio (0.5\le P/D\le1.4);
- first-quadrant ahead operation (J\ge0), with the current numerical envelope sampled over (0\le J\le1.5).

## 3. Full-scale section-drag correction

The candidate curves include an explicit ITTC-1978 section-drag correction as used by Holtrop & Mennen (1982). The implementation uses:

[
c_{0.75}=2.073\frac{A_E}{A_0}\frac{D}{Z}
]

[
\frac{t}{c}=\left(0.0185-0.00125Z\right)\frac{D}{c_{0.75}}
]

[
\Delta C_D=(2+4t/c)
\left[0.003605-
\left(1.89+1.62\log_{10}(c_{0.75}/k_p)\right)^{-2.5}\right]
]

with default blade roughness (k_p=30\,\mu m), and:

[
K_{T,s}=K_{T,m}+0.3\Delta C_D(P/D)\frac{c_{0.75}Z}{D}
]

[
K_{Q,s}=K_{Q,m}-0.25\Delta C_D\frac{c_{0.75}Z}{D}
]

The correction is checked against the Holtrop–Mennen example: (D=8) m, (Z=4), (A_E/A_0=0.7393), (P/D=1.037), yielding (c_{0.75}\approx3.065) m, (t/c\approx0.03524), and (\Delta C_D\approx0.000956).

The 30 μm roughness is a standard preliminary assumption, not a measured target-blade roughness. A target-specific surface condition and propeller geometry must replace it when available.

## 4. Candidate grid

The generated envelope includes 45 combinations:

- (Z\in\{4,5,6\});
- (A_E/A_0\in\{0.55,0.70,0.85\});
- (P/D\in\{0.7,0.9,1.0,1.1,1.3\}).

These are sensitivity candidates inside the B-series regression domain. They are not claims about the target vessel's actual propeller.

For each candidate, the report includes:
- exact cubic (K_T(J)) and (K_Q(J)) coefficients for the model-reference (R_n=2\times10^6) curve;
- exact cubic coefficients after the ITTC-1978 correction at the central diameter prior;
- (K_T), (K_Q) and open-water efficiency samples across (J=0) to 1.5;
- the diameter prior range propagated from the eight nearest S1-S20 cases.

Because (P/D), EAR and (Z) are fixed, collecting the original multivariate polynomial terms by the power of (J) yields an exact cubic polynomial. No regression or curve-fitting approximation is added.

## 5. Validation

Automated tests verify:
1. exactly 39 (K_T) and 47 (K_Q) source terms;
2. published first/last coefficient values;
3. B4-70 at (P/D=1.0), EAR=0.70, (J=0.5);
4. exact equivalence between the direct 39/47-term sums and the generated cubic polynomial;
5. the ITTC-1978 correction against the Holtrop–Mennen worked example;
6. positive (\Delta K_T) and negative (\Delta K_Q) for the full-scale correction;
7. failure for propeller geometries outside the published family limits.

## 6. Important limitations

This is a fixed-pitch open-water propeller family. It does not supply:
- a confirmed single-screw or twin-screw architecture;
- a target propeller blade count, EAR, P/D or actual diameter;
- shaft RPM, engine/gearbox map or CPP pitch schedule;
- target resistance, thrust deduction or propeller-hull interaction;
- aperture clearance, cavitation, erosion, strength or vibration validation.

The Yoshimura prior subset is single-propeller/single-rudder. The propeller diameter ratio is therefore conditional on that reference architecture and must not be transferred to a twin-screw target without a separate prior.

The B-series is a conventional fixed-pitch propeller family. If the selected target uses a CPP, B-series is a preliminary geometric surrogate only; a CPP-specific open-water curve or maker data is required.

No propeller curve is inserted into `configs/ship_parameters.example.yaml` by this workflow. The target MMG model remains non-executable until propulsion layout, resistance, shaft operating point and rudder particulars are closed.

## 7. Reproduce the envelope

```bash
python scripts/build_target_propeller_open_water_envelope.py \
  --json-out results/target_cargo_1000t_propeller_open_water_envelope.json
```

Implementation:
- `data/empirical_priors/wageningen_b_series_re2e6.csv`
- `src/shipnav/ship_model/wageningen_b_series.py`
- `scripts/build_target_propeller_open_water_envelope.py`
- `tests/test_wageningen_b_series.py`
- `tests/test_target_propeller_open_water_envelope.py`
