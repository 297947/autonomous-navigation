"""Full horizon traffic and bank constraints with paired move grids."""

import json
from pathlib import Path
from time import perf_counter
from types import SimpleNamespace

import casadi as ca

from scripts.run_p65_traffic import ENCOUNTER_CONFIG, ENVELOPE, EncounterAssessor, fixture
from scripts.run_p652_rolling import SAT
from scripts.run_p653_following import run
from shipnav.local_planner import nmpc_traffic as nt
from shipnav.local_planner.channel import Channel

CASES = [
    (name, width, block)
    for name, width in (("head", 320), ("cross", 340), ("slow", 200))
    for block in (1, 8)
] + [("slow", 140, 8), ("missing", 200, 8), ("intrusion", 200, 8)]


def snapshot(name, width, block, *, center_guess=False):
    setup, target = fixture(name)
    a = SimpleNamespace(**setup)
    channel = Channel.from_setup(a, width)
    plan = nt.tp.plan_local_trajectories(
        **setup, contacts=(target,), assessor=EncounterAssessor(ENCOUNTER_CONFIG)
    )
    plan = nt.select_independent(plan, a, (target,), a.now_s, ENVELOPE)
    row = dict(case=name, width_m=width, tail_block_s=block, status="review")
    if not a.traffic_snapshot_complete or plan.status != nt.tp.PlanStatus.RANKED:
        return row | dict(reason=plan.reason)
    guide = next(
        c.rollout for c in plan.candidates if c.intent.candidate_id == plan.preferred_candidate_id
    )
    (assessment,) = plan.encounters.assessments
    paths = (target.path, *nt.alternatives(target.path, ENVELOPE))

    def peak(points):
        return max(abs(channel.cross(p.state.x_m, p.state.y_m)) for p in points)

    row.update(seed=plan.preferred_candidate_id, seed_peak_m=peak(guide))
    start = perf_counter()
    try:
        points, commands, metrics = nt.channel_preview(
            a, guide, paths, assessment, SAT, channel, tail_block=block, center_guess=center_guess
        )
        row.update(
            metrics,
            status="verified_preview",
            peak_m=peak(points),
            samples=len(points),
            holds=len(commands),
        )
    except (ValueError, RuntimeError, ArithmeticError) as exc:
        row.update(reason=str(exc).splitlines()[-1])
    return row | dict(elapsed_s=perf_counter() - start)


ROLLING = [(140, False, 200), (300, False, 200), (400, True, 200)]
BASE = Path(__file__).resolve().parents[1] / "results/p661_channel.json"


def report(rows, runs, centered):
    baseline = json.loads(BASE.read_text())
    lookup = {(r["distance_m"], r["slow"], r["width_m"]): r for r in baseline["runs"]}
    for case, row in zip(CASES, rows, strict=True):
        if case != (row["case"], row["width_m"], row["tail_block_s"]):
            raise ValueError("unmatched snapshot")
    paired = []
    for case, r in zip(ROLLING, runs, strict=True):
        d, s, w = case
        if (d, s) != (r["distance_m"], r["slow"]):
            raise ValueError("unmatched rolling case")
        old = lookup[case]
        trace = r["trace"]
        long = [t for t in trace if t.get("mode") == "long_preview"]
        for t in long:
            if not (t["bank_m"] >= 0 and t["min_gap_m"] >= t["reserve_m"] >= t["preferred_m"]):
                raise ValueError("long preview audit failed")
        paired.append(
            dict(
                width_m=w,
                baseline_end_s=old["end_s"],
                baseline_peak_m=old["peak_m"],
                accepted_long=len(long),
                rejected_long=sum(k.endswith("@100s") for t in trace for k, _ in t["rejected"]),
                **r,
            )
        )
    return dict(
        casadi=ca.__version__,
        servo=vars(SAT),
        baseline=BASE.name,
        horizon_s=100,
        near_s=12,
        rolling_tail_block_s=8,
        snapshots=rows,
        centered_cross=centered,
        rolling=paired,
    )


if __name__ == "__main__":
    rows = [snapshot(*c) for c in CASES]
    runs = [
        run(d, s, hybrid_width_m=w, channel_nmpc=True, long_preview=True) for d, s, w in ROLLING
    ]
    centered = [snapshot("cross", 340, b, center_guess=True) for b in (1, 2, 4, 8)]
    print(json.dumps(report(rows, runs, centered), indent=2, allow_nan=False))
