"""Offline P5.14 comparisons. Only the simulated observer sees current target truth."""

import argparse
import json
from dataclasses import replace
from math import cos, hypot, radians, sin
from pathlib import Path

import scripts.run_p511_mixed_fleet as fleet
from scripts.run_p57_reciprocal_colav_benchmark import fleet_sensor
from shipnav.local_planner.colregs import RiskEvidence
from shipnav.local_planner.noncooperative import ManeuverEnvelope
from shipnav.local_planner.trajectory_planner import _ground
from shipnav.simulation.closed_loop_colav import (
    PastClearEvidence,
    ScriptedVessel,
    SimulationStatus,
    TruthLeg,
    run_closed_loop,
)
from shipnav.simulation.reciprocal_colav import run_reciprocal_colav

ENVELOPE = ManeuverEnvelope(radians(5), 10, 0.2)


def enable(agent):
    policy = replace(agent.config.continuation_policy, continue_overtaking=True)
    return replace(agent, config=replace(agent.config, continuation_policy=policy))


def observer(agent):
    """Single scripted target. Two consecutive exact fixes ahead and opening."""
    sense = fleet_sensor()
    previous = None

    def sample(now, own, poses):
        nonlocal previous
        snapshot = sense(now, own, poses)
        target, = poses
        contact, = snapshot.contacts
        dx, dy = own.x_m-target.position_m[0], own.y_m-target.position_m[1]
        vx, vy = _ground(own)
        u, v = target.ground_velocity_mps
        h = target.heading_rad
        margin = (agent.setup.domain.hull.bounding_radius_m + target.hull.bounding_radius_m
                  + agent.config.clearance_margin_m + contact.position_error_bound_m)
        if (h is None or dx*cos(h)+dy*sin(h) <= margin
                or dx*(vx-u)+dy*(vy-v) <= hypot(dx, dy)*agent.config.minimum_opening_speed_mps):
            previous = None
            return snapshot
        verified = previous == (target.vessel_id, now-10)
        previous = (target.vessel_id, now)
        if not verified:
            return snapshot
        context = replace(contact.context, risk=RiskEvidence.INDEPENDENTLY_ASSESSED_NO_RISK)
        evidence = PastClearEvidence(target.vessel_id, now, "two exact synthetic observer fixes")
        return replace(snapshot, contacts=(replace(contact, context=context),),
                       clearance=(evidence,))

    return sample


def independent(name, *, expanded=True, rolling_response=None, separation_m=140,
                require_seed_reserve=True):
    a, b = fleet.pair(*fleet.cases()["overtaking"])
    a = enable(a)
    if expanded:
        cfg = replace(a.setup.rollout_config, max_candidates=20,
                      heading_offsets_rad=tuple(map(radians, (0, -10, -20, -35, 35,
                                                              -55, 55, -65, 65))))
        a = replace(a, setup=replace(a.setup, rollout_config=cfg))
    legs = [TruthLeg(0, (2.5, 0), 0)]
    if name == "slow":
        legs.append(TruthLeg(35, (2, 0), 0))
    elif name in ("turn", "outside"):
        angle = radians(5 if name == "turn" else 20)
        legs.append(TruthLeg(35, (2.5*cos(angle), 2.5*sin(angle)), angle))
    elif name != "steady":
        raise ValueError("unknown target behavior")
    target = ScriptedVessel("B", (separation_m, 0), b.setup.domain.hull,
                            tuple(legs), b.setup.own_status)
    r = run_closed_loop(a.setup, a.config, a.tracking, a.encounter, (target,), observer(a),
                        envelope=ENVELOPE, rolling_response=rolling_response,
                        require_seed_reserve=require_seed_reserve)
    return {
        **({"servo": r.servo_diagnostics} if rolling_response is not None else {}),
        "status": r.status, "reason": r.reason, "end_s": r.executed[-1].time_s,
        "min_gap_m": r.minimum_truth_hull_gap_bound_m, "max_xte_m": r.maximum_cross_track_m,
        "pending": r.pending_clearance_ids, "active": r.active_overtaking_ids,
        "release_s": next((c.start_s for c in r.cycles if any(x.accepted for x in c.clearance)
                           and not c.pending_clearance_ids), None),
        "actions": [(c.start_s, c.selected_candidate_id) for c in r.cycles],
    }


def cooperative():
    specs = tuple(map(enable, fleet.pair(*fleet.cases()["overtaking"])))
    r = run_reciprocal_colav(specs, replace(fleet.CONFIG, cooperative_mpc=True))
    return {"status": r.status, "end_s": r.end_s, "min_gap_m": r.minimum_truth_gap_m,
            "contracts": sum(c.agents[0].contract is not None for c in r.cycles),
            "release_s": next((c.start_s for c in r.cycles if all(
                not a.pending_ids and any(x.accepted for x in a.clearance) for a in c.agents
            )), None)}


def validate(report):
    for key in ("cooperative", "steady", "slow"):
        case = report[key]
        if (case["status"] != SimulationStatus.ROUTE_REJOINED
                or case["release_s"] is None or case["release_s"] >= case["end_s"]
                or case["min_gap_m"] <= 0 or case.get("active") or case.get("pending")):
            raise RuntimeError(f"overtaking recovery changed for {key}")
    if report["original_grid"]["reason"] != "no_robust_candidate":
        raise RuntimeError("original grid unexpectedly passed")
    turn, outside = report["turn"], report["outside"]
    if (turn["status"] != SimulationStatus.REVIEW_HALT or turn["end_s"] != 160
            or outside["status"] != SimulationStatus.MONITOR_HALT or outside["end_s"] != 34
            or outside["reason"] != "target_heading_bound_exceeded"
            or any(not row["active"] or row["release_s"] is not None for row in (turn, outside))):
        raise RuntimeError("review or monitor behavior changed")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--json-out", type=Path, required=True)
    args = parser.parse_args()
    report = {"cooperative": cooperative(), "original_grid": independent("steady", expanded=False)}
    for name in ("steady", "slow", "turn", "outside"):
        report[name] = independent(name)
        print(name, report[name]["status"], flush=True)
    validate(report)
    args.json_out.write_text(json.dumps(report, indent=2, allow_nan=False)+"\n")
