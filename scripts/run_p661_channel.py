"""P6.6.1 matched strip trials and a deliberately off-channel reference."""

import json
from pathlib import Path

import casadi as ca

from scripts.run_p653_following import SAT, fleet, run
from scripts.run_p654_hybrid import CASES
from shipnav.local_planner.channel import SOLVE_BUFFER_M, Channel
from shipnav.local_planner.nmpc_tracking import TrackingExperiment

BASE = Path(__file__).resolve().parents[1] / "results/p654_hybrid.json"


def edge_trial(width=57.35, steps=12, *, aggressive=False):
    setup = fleet.pair(*fleet.cases()["overtaking"])[0].setup
    channel = Channel.from_setup(setup, width)
    ref = [
        (4.5 * i, 15.0, 0.35) if aggressive else (4.5 * i, 0.0, 0.0) for i in range(1, steps + 1)
    ]
    guide = (
        None if aggressive else [(0.02 * i, setup.current.shaft_rps) for i in range(1, steps + 1)]
    )
    result = dict(width_m=width, steps=steps)
    for name, bounds in (("unconstrained", None), ("constrained", channel)):
        solver = TrackingExperiment(
            setup.profile,
            setup.limits,
            steps=steps,
            response=SAT,
            timed_route=True,
            guided=not aggressive,
            channel=bounds,
        )
        try:
            preview = solver.preview(setup.initial, setup.current, reference=ref, guide=guide)
        except (ValueError, RuntimeError, ArithmeticError) as exc:
            result[name] = dict(failure=str(exc).splitlines()[-1])
        else:
            result[name] = dict(
                min_margin_m=min(channel.margin(x) for x, _ in preview),
                final_y_m=preview[-1][0].y_m,
                max_prediction_error_m=solver.preview_error_m,
            )
    return result


def report(rows, edge, aggressive):
    baseline = json.loads(BASE.read_text())
    cases = []
    for (d, slow, w), old, r in zip(CASES, baseline["runs"], rows, strict=True):
        if (d, slow, w) != (old["distance_m"], old["slow"], old["width_m"]) or (d, slow) != (
            r["distance_m"],
            r["slow"],
        ):
            raise ValueError("unmatched case")
        accepted = [t for t in r["trace"] if "mode" in t]
        if any(
            not (t["bank_m"] >= 0 and t["min_gap_m"] >= t["reserve_m"] >= t.get("preferred_m", 0))
            for t in accepted
        ):
            raise ValueError("preview audit failed")
        cases.append(
            dict(
                width_m=w,
                baseline_end_s=old["end_s"],
                baseline_peak_m=old["peak_m"],
                temporary_cycles=sum(t["mode"] == "temporary" for t in accepted),
                min_bank_m=min((t["bank_m"] for t in accepted), default=None),
                first_lateral_s=next(
                    (t["time_s"] for t in accepted if t["mode"] == "lateral"), None
                ),
                **r,
            )
        )
    return dict(
        casadi=ca.__version__,
        servo=vars(SAT),
        baseline=BASE.name,
        solver_buffer_m=SOLVE_BUFFER_M,
        synthetic_potential_risk=True,
        cycles_limit=24,
        slow_at_s=35,
        leader_mps=[2.5, 2.0],
        edge=edge,
        aggressive_reference=aggressive,
        runs=cases,
    )


if __name__ == "__main__":
    rows = [run(d, slow, hybrid_width_m=w, channel_nmpc=True) for d, slow, w in CASES]
    print(
        json.dumps(
            report(rows, edge_trial(), edge_trial(60.0, 20, aggressive=True)),
            indent=2,
            allow_nan=False,
        )
    )
