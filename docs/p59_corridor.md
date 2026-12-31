# P5.9 straight corridor and heading resolution

Use the optional `StaticWater.corridor` to intersect an existing water box or
buffered chart with a finite straight corridor. Supply two ENU endpoints and
positive widths to the left and right looking from start toward end. Each
vessel uses its own circumscribed hull radius, additional clearance and largest
position padding along the path. The padded centre path must lie strictly
inside both banks and both end caps. Convexity covers linear chords between
samples. The same gate checks candidate trajectories and the supervisor's
independent replay. Without a corridor, existing coverage checks are unchanged.

The benchmark uses the P5.8 pair with distinct hydrodynamic prior samples,
the same provisional hull dimensions, a 100 s forecast and a maximum 10 s
execution prefix. The refined set adds two starboard offsets of 10 and 20
degrees to the existing 0 and ±35 degree options. All shaft options, action
deadlines, sensor residual limits and dynamic domain checks remain unchanged.

| Synthetic width | Heading set | Result |
| --- | --- | --- |
| 400 m | Original | B has no eligible candidate at the initial decision |
| 400 m | Refined | Both ships pass and regain their tracks at 220 s |
| 200 m | Refined | B has no eligible candidate at 30 s |

In the completed run, the peak absolute cross-track excursions are 68.25 m
and 73.06 m. The smaller remaining corridor margin after padding is 97.80 m.
The minimum circumscribed hull gap is 38.94 m, above the fixture's 10 m
monitor threshold. In the wide P5.8 variable-prior scenario the peak excursion
was 222.76 m and the minimum gap was 179.60 m. Both width and heading set
change between these experiments. Reduced lateral excursion comes with less
inter-vessel separation. No operational clearance threshold follows from this
comparison. A failed finite search does not establish physical impossibility.

The fixture retains the open-water encounter proxy and synthetic independent
clearance signal from 100 s onward. The corridor models geometry only. Inland
traffic rules, bends, flow, depth, bank forces and autonomous clearance inference
remain outside this experiment. Widths and offset choices are scenario inputs.

Run from the installed repository with these commands.

    python -m pytest -q tests/test_p59_corridor.py
    python -m scripts.run_p59_corridor --json-out results/p59_corridor.json
