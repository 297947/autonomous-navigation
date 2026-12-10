# Data-driven propeller open-water and MMG thrust model

**Status:** generic polynomial evaluator and multi-propeller thrust aggregation implemented; target propeller curve and architecture remain unselected.

## 1. Purpose

The target's propulsion architecture is not yet confirmed. The project now has a reusable propeller module that accepts measured or published (K_T(J)) and (K_Q(J)) curves and computes each propeller's thrust, torque and shaft power. It supports multiple independently controlled propellers and differential-thrust yaw moments.

The module deliberately does not select a Wageningen series, pitch ratio, blade count, or curve for the target vessel.

## 2. Open-water curve contract

An `OpenWaterPolynomial` stores:

[
K_T(J)=sum_{i=0}^{n} a_iJ^i,qquad
K_Q(J)=sum_{i=0}^{n} b_iJ^i
]

The caller supplies the valid (J) interval. The model rejects extrapolation outside that interval.

For one propeller:

[
J=rac{U_A}{nD},quad U_A=u(1-w_P)
]

[
T=ho n^2D^4K_T,qquad
Q=ho n^2D^5K_Q
]

[
T_{mathrm{hull}}=(1-t_P)T,qquad
P_{mathrm{shaft}}=2pi nQ
]

The axial force is applied at the propeller station. The body-wrench aggregator computes the yaw moment caused by an off-centre propeller; independent shaft rates therefore produce differential-thrust yaw.

## 3. Validation against a public curve

The unit tests use the CP401 four-blade controllable-pitch propeller polynomial published in Kołodziej's 2024 M1102 thesis:
- (K_T) coefficients: 0.40274, -0.32945, -0.18264, 0.21775, -0.10393;
- (K_Q) coefficients: 0.05797, -0.04782, -0.00262, 0.00280, -0.00424.

Source: thesis Appendix 1, Figure 110, and the parameter ledger `data/reference_vessels/nelton_m1102_phd_2024/parameter_audit.yaml`.

This is a test fixture and a separate cargo-ship reference, not a target-ship propeller selection. The curve is only valid for the reported CP401 geometry/pitch setting and the source's tested advance-ratio domain.

## 4. Multi-propeller support

`evaluate_propulsion_loads` accepts one operating point and one curve per propeller station. The tests verify:
- single-propeller thrust, torque and shaft power against the CP401 polynomial;
- zero yaw moment for symmetric twin-screw thrust;
- non-zero yaw moment for differential thrust;
- rejection of duplicate stations, missing curves, invalid wake fraction and out-of-domain advance ratio.

This provides the force layer for the twin-screw/twin-rudder hypothesis. It does not yet model propeller-propeller interaction, local wake-field changes, reverse operation or CPP pitch dynamics.

## 5. Target integration requirements

For a confirmed target propeller, supply:
- propeller count, diameter, blade count, rotation and shaft-line positions;
- (K_T(J)) and (K_Q(J)) curves for each pitch setting;
- shaft-rate or CPP pitch operating map;
- nominal wake fraction and thrust deduction for the target hull/loading condition;
- shallow-water changes to wake and open-water inflow, if validated.

The current empirical (D_P/d) prior can be used only as a sizing sensitivity. It is not a measured diameter and does not choose a propeller series.

## 6. Implementation

- `src/shipnav/ship_model/propeller_open_water.py`
- `src/shipnav/ship_model/propulsion_layout.py`
- `tests/test_propeller_open_water.py`

The target parameter file remains unchanged until the target's propulsion architecture and propeller curve are identified.


## 7. Constant propeller-wake mode from the Yoshimura prior

The generic MMG backend now supports three wake-law modes:
- `constant`: hold (w_P=w_{P0}) during manoeuvring;
- `gaussian`: use an explicitly supplied drift-decay coefficient;
- `mmg_c1c2`: use separate positive/negative drift branches with explicitly supplied (C_1/C_2).

The constant mode is important because the Yoshimura-Masumoto manoeuvring method treats propeller effective wake as approximately constant during manoeuvring. The 2025 epsilon regression and the S1-S20 prior now provide an implied empirical (w_{P0}) distribution. A prior sample can construct this mode directly:

```python
wake_law = PropellerWakeLaw.from_prior_sample(prior_sample)
```

This constructor only uses the sample's `propeller_wake_prior.w_P0`; it does not invent drift-dependent (C_1/C_2). The implied wake remains a prior, not a measured target-vessel value. The propeller open-water curve, pitch, thrust deduction, shaft position and rudder data are still required before the target MMG model can be run as a physically identified vessel.
