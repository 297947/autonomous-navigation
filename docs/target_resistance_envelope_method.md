# Target cargo resistance envelope using Holtrop–Mennen 1984

**Status:** 108 deep-water resistance scenarios generated from the provisional 1,000 t displacement geometry. This is a preliminary resistance prior, not measured target-vessel resistance.

## 1. Method selection

Holtrop–Mennen 1984 is selected for the first resistance estimate because it is intended for displacement merchant hulls and uses principal dimensions plus conventional hull-form coefficients. The provisional target geometry lies inside the commonly stated application ranges:
- L/B = 5.379 (typical 3.9–15);
- B/T = 3.0 (typical 2.1–4.0);
- derived Cb = 0.7464;
- scenario Cp = 0.754–0.777 (typical 0.55–0.85);
- Froude number over 2–6 m/s = approximately 0.092–0.275.

The method estimates deep-water calm-water resistance from ITTC-1957 friction, hull form factor, wave resistance, bulb, transom, appendages and correlation allowance. The current target envelope sets transom and appendage areas to zero because no target arrangement drawing exists, and varies bulb geometry explicitly.

## 2. Scenario envelope

The 108 cases span:

| Parameter | Scenarios | Reason |
|---|---|---|
| Midship coefficient C_M | 0.96, 0.98, 0.99 | plausible full-bodied cargo sections |
| Waterplane coefficient C_WP | 0.85, 0.90, 0.95 | unknown waterplane shape |
| LCB relative to amidships | −2%, 0%, +2% LWL | no target hydrostatics available |
| Stern shape factor | 0, +10 | normal and U-shaped afterbody |
| Bulb transverse area | 0, 4 m² | no bulb versus modest bulb |

All 108 combinations use the same provisional geometry (Lpp=48.41 m, B=9.0 m, T=3.0 m, displacement volume 975.61 m³). The method's water properties are ρ=1,025 kg/m³ and ν=1.19×10⁻⁶ m²/s.

The speed grid is 2.0–6.0 m/s in 0.5 m/s increments. This covers approximately 3.9–11.7 kn and remains in the low-Froude range for this hull.

## 3. Output and MMG conversion

For each scenario and speed, the estimator reports:
- frictional, viscous-hull, appendage, wave, bulb, transom and correlation resistance;
- total resistance (R_T);
- effective power (P_E=R_T U);
- Froude and Reynolds numbers;
- the MMG longitudinal resistance coefficient:

[
R'_0(U)=\frac{R_T(U)}{\tfrac12\rho L_{pp}T U^2}
]

The resulting speed-indexed (R'_0) arrays can be loaded into the existing `ResistanceCoefficientCurve` interface. They remain scenario curves; do not average the hull-form scenarios into one apparently exact target curve.

## 4. Validation

The implementation is cross-checked against the Holtrop 1984 published worked-example form factor:
- L_R ≈ 81.385 m;
- (1+k_1≈1.185).

It also checks the published example friction and appendage resistance at 25 kn. Target tests verify positive finite resistance, zero bulb/transom terms when the corresponding areas are zero, positive MMG R0-prime curves, and rejection outside the typical Cp range.

## 5. Limitations and uncertainty

Holtrop–Mennen is a regression method, not a substitute for a towing-tank test, CFD or sea trial. Typical accuracy is often quoted around ±5–10% for conventional hulls inside the regression domain; uncertainty can be larger for unusual or shallow-water operation.

This envelope does not include:
- shallow-water blockage, squat or bank effects;
- current, wind or wave-added resistance;
- fouling/service margins;
- appendage drag, because target rudder/skeg/shaft geometry is unknown;
- transom drag, because immersed transom area is unknown;
- target-specific loading trim and hydrostatics.

The scenario spread is an engineering sensitivity envelope, not a statistical confidence interval.

## 6. Reproduce

```bash
python scripts/build_target_holtrop_resistance_envelope.py \
  --json-out results/target_cargo_1000t_holtrop_resistance_envelope.json
```

Implementation:
- `src/shipnav/ship_model/holtrop_mennen_1984.py`
- `scripts/build_target_holtrop_resistance_envelope.py`
- `tests/test_holtrop_mennen_1984.py`

Primary sources:
- Holtrop & Mennen (1982), “An approximate power prediction method,” *International Shipbuilding Progress*, 29(335), 166–170.
- Holtrop (1984), “A statistical re-analysis of resistance and propulsion data,” *International Shipbuilding Progress*, 31(363), 272–276.
- Formula and worked-example cross-check: https://engineeringbible.com/maritime/holtrop-mennen/
