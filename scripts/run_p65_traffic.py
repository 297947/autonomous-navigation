"""Single 100 s planning snapshots. No own or target truth is executed."""

import json
from dataclasses import replace
from math import pi, radians
from time import perf_counter

import casadi as ca

from scripts.run_p54_trajectory_benchmark import ENCOUNTER_CONFIG, contact, profile_fixture
from scripts.run_p64_servo import RESPONSE
from scripts.run_p510_cargo import prepare, scenarios
from scripts.run_p514_overtaking import ENVELOPE
from shipnav.local_planner.colregs import EncounterAssessor
from shipnav.local_planner.nmpc_traffic import refine

CASES = {
    "head": ((720, 0), (-4.5, 0), pi),
    "cross": ((330, -330), (0, 4.5), pi / 2),
    "slow": ((230, 0), (2, 0), 0),
    "intrusion": ((12, 0), (-4.5, 0), pi),
    "missing": ((1000, 300), (5, 0), 0),
}


def fixture(name):
    profile = prepare(*next(scenarios())).profile
    a = profile_fixture(profile, 100)
    a["rollout_config"] = replace(
        a["rollout_config"],
        max_candidates=20,
        heading_offsets_rad=tuple(map(radians, (0, -10, -20, -35, 35, -55, 55, -65, 65))),
    )
    return a, contact(a, name, *CASES[name], error=None if name == "missing" else 2)


def run(name):
    setup, target = fixture(name)
    start = perf_counter()
    row = refine(setup, target, EncounterAssessor(ENCOUNTER_CONFIG), ENVELOPE, RESPONSE)
    return row | dict(elapsed_s=perf_counter() - start)


if __name__ == "__main__":
    rows = {k: run(k) for k in CASES}
    print(
        json.dumps(
            dict(casadi=ca.__version__, horizon_s=100, cases=rows), indent=2, allow_nan=False
        )
    )
    for name, row in rows.items():
        expected = "review" if name in ("intrusion", "missing") else "verified_preview"
        if row["status"] != expected:
            raise SystemExit(1)
