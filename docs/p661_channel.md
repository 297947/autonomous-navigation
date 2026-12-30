# P6.6.1 | Hard straight-channel bounds inside NMPC

[Recorded runs](../results/p661_channel.json) use the same cases as
[P6.5.4](p654_hybrid.md). Install the project with the mpc-casadi extra.

    OPENBLAS_NUM_THREADS=1 python -m pytest -q tests/test_p661_channel.py
    OPENBLAS_NUM_THREADS=1 python -m scripts.run_p661_channel > results/p661_channel.json

## Geometry and replay

Enable with channel_nmpc=True and hybrid_width_m set to the full width.
The channel follows one straight ENU leg. The timed guide can turn but never
changes the bank axis. At each one-second IPOPT node constrain both banks
for the position reference and for all four rotated corners of the hull.
For heading relative to the channel axis, corner coordinates across the
channel equal cross-track displacement plus signed half-length times sine
and signed half-beam times cosine. The dimensions come from HullEnvelope.

Preserve the previous center bound with full disk radius, position error
and half a second of maximum translational motion. Corner bounds include
the reference offset and an angular displacement allowance equal to corner
radius times heading error in radians. The disk bound remains conservative
for every orientation under the assumed translational speed limit.
Tighten solver inequalities by an additional 0.01 m only during optimization.
This numerical allowance cannot establish a bound on prediction error.

Check the initial state, numeric MMG replay and entire 100 s preview using
the rectangle's projected half-span and the original disk gate. No clipping.
The 12 s tracking solve uses this geometry directly. The rest of the preview
still uses the existing conditional tail, so an admissible tracking solution
can be rejected later. All original traffic, reserve and execution checks apply.

## Temporary slowing

Before the first lateral maneuver, a failed long-range speed-match screen
can trigger a search for lateral tracking. If all lateral options fail,
allow a temporary straight prefix only after a fresh 100 s four-branch
following check, no predicted pass, preferred reserve and bank checks.
Reconsider at the next ten-second boundary. Never reset a turning ship to
straight following. This option changes both the solver and fallback policy,
so paired traffic runs measure their combined effect. The edge trial isolates
the solver change with the same reference and no traffic.

## Limitations

The observer flags potential risk synthetically and supplies no clearance.
The scripted speed drop occurs at 35 s and becomes visible on subsequent
observations. Runs retain overtaking duty and cannot establish completed
passage. Width constrains own ship in an ideal strip. The experiment excludes
ENC bank geometry, hydrodynamic bank effects and real-world certification.

## Active-bound test

A synthetic 57.35 m strip deliberately leaves just 0.0554 m of center
motion after the P6.5.4 disk and uncertainty buffers. For 12 one-second
steps, both trackers receive a straight timed reference and an actuator
guide whose rudder increases by 0.02 rad per step at the initial shaft rate.
The tracker without bank constraints reaches 0.2051 m of lateral motion
and violates the buffered limit by 0.1497 m. The constrained tracker reaches
0.0454 m with 0.0100 m remaining in numeric replay. These are distances
to the buffered bound, not physical hull-to-bank clearances.

A separate 60 m test demands a 15 m lateral displacement and 0.35 rad
heading from the first sample for 20 s without an actuator guide. Both
versions exhaust IPOPT's 100 iterations. The report retains these failures.
An iteration limit is insufficient evidence of physical infeasibility.

## Traffic results

Every distance and width is in meters. Times in seconds describe the last
committed state. The 240 s run exhausts the cycle budget. The other eight
halt for review. All retain responsibility for B.

| Initial spacing | Peer | Width | P6.5.4 end | P6.6.1 end | Peak XTE | Minimum executed hull gap bound |
|---:|---|---:|---:|---:|---:|---:|
| 140 | steady | 200 | 0 | 0 | 0 | no execution |
| 300 | steady | 140 | 70 | 70 | 0 | 143.81 |
| 300 | steady | 200 | 110 | 110 | 10.67 | 98.99 |
| 300 | steady | 300 | 150 | 150 | 43.60 | 52.08 |
| 400 | steady | 200 | 240 | 240 | 0 | 152.38 |
| 400 | slows | 140 | 40 | 110 | 0 | 171.51 |
| 400 | slows | 200 | 90 | 90 | 10.99 | 187.27 |
| 400 | slows | 300 | 200 | 200 | 38.95 | 31.23 |
| 500 | slows | 200 | 150 | 150 | 8.15 | 160.35 |

Seven temporary prefixes in the 140 m strip recover the P6.5.3 following
duration for the slowing peer. At 110 s, the proposed minimum expanded
gap is 5.955 m against a 6.663 m preferred reserve. Reject that prefix.
This is the only change in end time. No improvement in completed passage
or lateral deviation is established. Across the nine runs, 28 candidate
solves hit the iteration cap. They remain in the rejection traces. The
minimum accepted buffered bank margin was 0.033 m, so these trials offer
little evidence of robustness to additional model error.
