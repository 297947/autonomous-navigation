# Coupling a published shallow-water resistance correction into conditional MMG

**Status:** resistance coupling and fixed-RPM solver correction implemented; paired CI verification pending. This remains a resistance-only sensitivity model, not a complete shallow-water manoeuvring model.

## 1. Why this step was added

The project previously calculated the Millward shallow-water resistance increment in a separate Holtrop resistance envelope, while the conditional 3-DOF MMG simulation still used the deep-water resistance curve. That meant the inland resistance penalty did not affect simulated surge dynamics or propeller operating point.

The conditional MMG pipeline now accepts an optional (H/T) ratio and builds its (R'_0(U)) curve using the published resistance increment.

## 2. Source equation and implementation

The source method reproduced by Zhang et al. (2025), Eq. (6), based on Millward (1989), is:

[
D_k=0.644(H/T)^{-1.72}
]

[
Delta R=R_FD_k
]

where (R_F) is the ITTC-1957 frictional resistance from the deep-water Holtrop-Mennen estimate. The corrected total resistance is:

[
R_{SW}=R_{DW}+Delta R
]

The corrected (R_{SW}(U)) is converted into a positive MMG resistance coefficient (R'_0(U)) using the same force scale as the deep-water curve. The conditional MMG backend then uses this curve in its surge force balance.

Published validation range used by the code: (1.2le H/Tle19.3).

## 3. Operating-point policy

The sweep uses a **constant nominal-speed** operating-point policy:
- nominal speed remains 4.5 m/s;
- at each (H/T), the propeller operating point is re-solved against the corrected total resistance;
- shaft RPM and shaft power are therefore allowed to increase with the shallow-water resistance penalty.

This is a conditional speed-maintenance calculation. No engine/gearbox map or maximum continuous rating is available, so the model does not establish that a real engine can supply the required power. A separate fixed-RPM analysis is still needed to estimate speed loss under a constrained shaft command.

## 4. Paired depth-ratio sweep

The new runner is:

`scripts/run_target_shallow_water_mmg_sweep.py`

It uses identical Yoshimura prior draws and random seed for the deep-water baseline and all shallow-water cases. The current automated sweep covers:

| H/T | Interpretation |
|---:|---|
| 19.3 | deep-water-like reference near the upper published bound |
| 4.0 | relatively deep channel |
| 3.0 | moderate under-keel clearance |
| 2.0 | shallow channel |
| 1.5 | very shallow channel |
| 1.2 | lower published method boundary |

For each depth ratio, the output compares:
- 35° starboard/port turning indices;
- 10°/10° and 20°/20° zig-zag timing/overshoot indices;
- manoeuvre completion rates;
- required shaft RPM and shaft power;
- water depth and Millward (D_k).

All comparisons are paired by sample ID and source S1-S20 case ID. A mismatch in the underlying prior draws is rejected.

## 5. What this does not model

Only the additional viscous-resistance term is changed. The following remain deep-water or provisional priors:
- hull sway/yaw derivatives and added masses;
- propeller wake, thrust deduction and rudder inflow;
- bank suction/cushion and channel-wall interaction;
- squat, trim, dynamic under-keel clearance and sinkage feedback;
- current, wind, waves and free-surface effects.

The cited shallow-water method was validated on a TPTR pusher-barge, not this single-screw cargo design. Therefore the result is a method-based engineering sensitivity, not target-vessel shallow-water validation.

## 6. Reproduction

```bash
python scripts/run_target_shallow_water_mmg_sweep.py \
  --sample-count 12 \
  --seed 20261210 \
  --dt-s 0.05 \
  --duration-s 120 \
  --h-over-t 19.3 4.0 3.0 2.0 1.5 1.2 \
  --water-domain freshwater \
  --json-out results/target_cargo_1000t_paired_shallow_water_mmg_sweep.json
```

The GitHub Actions workflow `.github/workflows/target-shallow-water-mmg-sweep.yml` runs the paired sweep and publishes its JSON artifact.

## 7. Next extension

After the resistance-coupled sweep is reviewed:
1. run a fixed-deep-water-RPM branch to quantify speed loss;
2. introduce a validated shallow-water correction to sway/yaw derivatives and added masses only if a suitable source dataset supports it;
3. add bank-effect and squat/UKC coupling as separate models;
4. compare with an inland vessel free-running dataset before calling the inland model validated.
