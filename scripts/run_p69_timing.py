"""Serial offline paired replay. Instrument only the scope of one P6.8 run."""

import json
import os
import platform
from contextlib import ExitStack
from dataclasses import asdict
from pathlib import Path
from time import perf_counter
from unittest.mock import patch

import casadi as ca
import numpy as np

from scripts import run_p68_comparison as bench
from shipnav.local_planner import dynamic_domain as dd
from shipnav.simulation import following

STAGES = (
    (bench.loop, "_track_contacts", "observe"),
    (bench.loop, "_run_plan", "plan"),
    (bench.loop, "select_independent", "screen"),
    (ca.Opti, "solve", "solve"),
    (bench.fb, "verify", "verify"),
    (following, "verify", "verify"),
    (bench.loop, "_truth_monitor", "monitor"),
)


def behavior(row):
    result = {k: v for k, v in row.items() if k not in ("wall_s", "decision_ms", "solves")}
    result["converged"] = [s["converged"] for s in row["solves"]]
    return json.loads(json.dumps(result, allow_nan=False))


def measure(pair, case, backend):
    cycles = []
    world = bench.world
    start = tick = 0.0

    def timed(fn, key):
        def invoke(*args, **kw):
            before = perf_counter()
            try:
                return fn(*args, **kw)
            finally:
                cycles[-1][key] += (perf_counter() - before) * 1000

        return invoke

    def finish(now):
        cycle = cycles[-1]
        total = (now - tick) * 1000
        cycle["other"] = total - sum(cycle.values())
        if cycle["other"] < 0:
            raise ValueError("overlapping stages")
        cycle["total"] = total

    def instrument(*args):
        target, sense = world(*args)

        def observe(*params):
            nonlocal tick, start
            now = perf_counter()
            if cycles:
                finish(now)
            else:
                start = now
            tick = now
            cycles.append(dict.fromkeys((key for _, _, key in STAGES), 0.0))
            return timed(sense, "observe")(*params)

        return target, observe

    with ExitStack() as stack:
        stack.enter_context(patch.object(bench, "world", instrument))
        stack.enter_context(patch.object(dd, "_screen_layer", backend))
        for obj, name, key in STAGES:
            stack.enter_context(patch.object(obj, name, timed(getattr(obj, name), key)))
        begin = perf_counter()
        row = bench.run(pair, case, "protected")
        finish(perf_counter())
    bench.validate(case, "protected", row)
    if len(cycles) != len(row["trace"]):
        raise ValueError("missing cycle")
    return behavior(row), dict(init_ms=(start - begin) * 1000, cycles_ms=cycles)


def summary(rows):
    totals = [r["total"] for r in rows]
    return dict(
        n=len(rows),
        over_1s=sum(t > 1000 for t in totals),
        p50_ms=float(np.median(totals)),
        p95_ms=float(np.percentile(totals, 95)),
        max_ms=max(totals),
        mean_ms={k: float(np.mean([r[k] for r in rows])) for k in rows[0]},
    )


def main():
    reference = {
        r["case"]: behavior(r)
        for r in json.loads(Path("results/p68_runs.json").read_text())
        if r["method"] == "protected"
    }
    pair = bench.setup_pair()
    backends = [("scalar", dd._scalar_screen_layer), ("batch", dd._screen_layer)]
    runs = []
    for i, case in enumerate(bench.CASES):
        for name, backend in backends[::-1] if i % 2 else backends:
            actual, timing = measure(pair, case, backend)
            if actual != reference[case.name]:
                raise ValueError(f"behavior mismatch {case.name} {name}: {actual}")
            runs.append(dict(case=case.name, backend=name, **timing))
            print(case.name, name, summary(timing["cycles_ms"])["p50_ms"], flush=True)
    stats = {}
    for name, _ in backends:
        groups = [r["cycles_ms"] for r in runs if r["backend"] == name]
        stats[name] = dict(
            first=summary([g[0] for g in groups]),
            subsequent=summary([r for g in groups for r in g[1:]]),
            overall=summary([r for g in groups for r in g]),
        )
    report = dict(
        python=platform.python_version(),
        system=platform.platform(),
        numpy=np.__version__,
        casadi=ca.__version__,
        threads={k: os.getenv(k) for k in ["OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS"]},
        cases=list(map(asdict, bench.CASES)),
        matches_p68_protected=True,
        runs=runs,
        stats=stats,
    )
    Path("results/p69_timing.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")


if __name__ == "__main__":
    main()
