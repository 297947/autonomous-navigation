# P5.11 mixed cargo fleet validation

Run from the installed repository with the existing P5.10 inputs.

    python -m pytest -q tests/test_p511_mixed_fleet.py
    python -m scripts.run_p511_mixed_fleet --json-out results/p511_mixed_fleet.json

[Machine-readable report](../results/p511_mixed_fleet.json)

Each participant has an independent MMG profile, geometry, loading identity,
shaft equilibrium, actuator limits, observation history and encounter memory.
Two instances of one hull design retain different actor and profile IDs.
The same-hull 900 t case uses the P5.10 constant-Cb draft approximation.
All masses denote displacement. These are synthetic open-water experiments.

## Manoeuvring input

For each profile, start fresh MMG integrations at its nominal speed and shaft
rate. Ramp the rudder to port and starboard up to 15 degrees subject to its
angle and rate limits. Over 60 s at 0.25 s intervals, divide track length by
absolute net unwrapped ground-course change in radians. Use the larger of
the two values and the previous 50 m floor as the domain turn input. The
existing domain policy applies its 0.02 factor. This proxy includes transient
response and requires calibration. It does not establish a steady turning
radius or operational clearance. The braking assumption remains 0.5 m/s².

## Acceptance criteria and limits

- Both head-on cases start 720 m apart at 4.5 m/s in a 400 m straight corridor.
  Require matching clocks, positive padded margins, a hull-circle gap above
  the synthetic 10 m threshold, reversal of longitudinal order, bilateral
  release and stable route rejoin. External synthetic clearance evidence starts
  at 100 s. Automatic inference of clearance remains open.
- For crossing, the two initial tracks intersect 360 m ahead of each ship.
  For overtaking, the smaller vessel at 4.5 m/s starts 140 m behind the larger
  vessel at 2.5 m/s. The 100 s forecasts assume constant target velocity.
  The stand-on participant cannot rely on its peer's future selected action.
  All its motion-, water- and rule-compatible candidates conflict with
  forecast traffic in these fixtures. The fleet stops before committing a step.
  The reported executed gap is null for those cases.
- The regression checks the expected halt separately from mission completion.
  A changed outcome needs review and a new baseline. The four deliberately
  selected fixtures cannot estimate a real-world success probability.
  No inland rule model, measured manoeuvring data or real traffic is used.
