"""Finite-horizon following sensitivity with conservative synthetic risk evidence."""

import json
from dataclasses import replace
from math import radians

import casadi as ca

from scripts.run_p514_overtaking import (
    ENVELOPE,
    ScriptedVessel,
    TruthLeg,
    enable,
    fleet,
    observer,
    run_closed_loop,
)
from scripts.run_p652_rolling import SAT
from shipnav.local_planner.colregs import RiskEvidence
from shipnav.ship_model.model_factory import create_dynamics_model
from shipnav.ship_model.servo_mmg import numeric_step


def run(
    distance,
    slow=False,
    cycles=24,
    *,
    hybrid_width_m=None,
    channel_nmpc=False,
    long_preview=False,
    adaptive_preview=False,
):
    a, b = fleet.pair(*fleet.cases()["overtaking"])
    a = enable(a)
    cfg = replace(
        a.setup.rollout_config,
        max_candidates=20,
        heading_offsets_rad=tuple(map(radians, (0, -10, -20, -35, 35, -55, 55, -65, 65))),
    )
    setup = replace(a.setup, rollout_config=cfg)
    legs = [TruthLeg(0, (2.5, 0), 0)]
    if slow:
        legs.append(TruthLeg(35, (2.0, 0), 0))
    target = ScriptedVessel(
        "B", (distance, 0), b.setup.domain.hull, tuple(legs), b.setup.own_status
    )
    sensor = observer(a)

    def sense(now, own, poses):
        snap = sensor(now, own, poses)
        # Explicit potential risk even before the 100 s CV screen sees conflict.
        return replace(
            snap,
            contacts=tuple(
                replace(c, context=replace(c.context, risk=RiskEvidence.POTENTIAL))
                for c in snap.contacts
            ),
            clearance=(),
        )

    r = run_closed_loop(
        setup,
        replace(a.config, max_cycles=cycles),
        a.tracking,
        a.encounter,
        (target,),
        sense,
        envelope=ENVELOPE,
        rolling_response=SAT,
        follow_only=hybrid_width_m is None,
        hybrid_width_m=hybrid_width_m,
        channel_nmpc=channel_nmpc,
        long_preview=long_preview,
        adaptive_preview=adaptive_preview,
    )
    last = r.executed[-1]
    return dict(
        distance_m=distance,
        slow=slow,
        status=r.status,
        reason=r.reason,
        end_s=last.time_s,
        final_speed_mps=last.state.surge_mps,
        min_hull_gap_m=r.minimum_truth_hull_gap_bound_m,
        peak_m=r.maximum_cross_track_m,
        active=r.active_overtaking_ids,
        trace=r.servo_diagnostics,
    )


CASES = ((140, False), (300, False), (400, False), (400, True), (500, True))


def straight_diagnostic():
    """Unobstructed straight run, independent of traffic and decisions."""
    own, _ = fleet.pair(*fleet.cases()["overtaking"])
    a = own.setup
    model = create_dynamics_model(a.profile)
    n = a.limits.shaft_min_rps

    def acceleration(u):
        return model._derivative((0, 0, 0, u, 0, 0), 0, n)[3]

    low, high = 2.0, a.initial.surge_mps
    if not acceleration(low) > 0 > acceleration(high):
        raise ValueError("equilibrium outside diagnostic bracket")
    for _ in range(50):
        mid = (low + high) / 2
        if acceleration(mid) > 0:
            low = mid
        else:
            high = mid
    x = a.initial
    actual = [a.current.rudder_rad, a.current.shaft_rps]
    for t in range(1, 601):
        x, actual = numeric_step(model, x, actual, [0.0, n], SAT, a.limits)
        if x.surge_mps <= 2.5:
            return dict(
                minimum_rps=n, equilibrium_mps=high, first_match_s=t, closure_m=x.x_m - 2.5 * t
            )
    raise ValueError("speed not reached within diagnostic budget")


def report(rows):
    return dict(
        casadi=ca.__version__,
        servo=vars(SAT),
        straight=straight_diagnostic(),
        synthetic_potential_risk=True,
        cycles_limit=24,
        slow_at_s=35,
        leader_mps=[2.5, 2.0],
        runs=rows,
    )


if __name__ == "__main__":
    print(json.dumps(report([run(*c) for c in CASES]), indent=2, allow_nan=False))
