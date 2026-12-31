"""P5.11 offline reciprocal encounters using separately rebuilt cargo profiles."""

import argparse
import json
from dataclasses import asdict, replace
from math import pi, radians
from pathlib import Path

import scripts.run_p510_cargo as cargo
from scripts.run_p54_trajectory_benchmark import profile_fixture
from scripts.run_p57_reciprocal_colav_benchmark import actor, fleet_sensor
from shipnav.local_planner.trajectory_planner import RouteReference, StraightCorridor
from shipnav.schemas.navigation import ShipState
from shipnav.ship_model.cargo_design import CargoDesign
from shipnav.simulation.closed_loop_colav import Phase, SimulationSetup, SimulationStatus
from shipnav.simulation.reciprocal_colav import FleetConfig, run_reciprocal_colav
from shipnav.simulation.turn_response import probe_turn_response

CONFIG = FleetConfig(10, 55, 2, 10, 0.6)


def pair(first, second, encounter, *, width=400, cfg=CONFIG):
    """Use distinct actor IDs even for two loading cases of the same design."""
    corridor = None
    a = ((0, 0), (1500, 0), 0)
    if encounter == "head_on":
        b = ((720, 0), (-900, 0), pi)
        corridor = StraightCorridor((-2000, 0), (2500, 0), width/2, width/2)
        release = 100
    elif encounter == "crossing":
        b = ((360, -360), (360, 1500), pi/2)
        release = 120
    elif encounter == "overtaking":
        b = ((140, 0), (2000, 0), 0)
        release = 160
    else:
        raise ValueError("unknown encounter")
    specs = []
    for name, peer, design, (start, end, heading) in (
        ("A", "B", first, a), ("B", "A", second, b)
    ):
        profile = cargo.prepare(name+"_"+design.geometry.vessel_id, design).profile
        args = profile_fixture(profile, 100)
        del args["traffic_snapshot_complete"]
        domain = args["domain"]
        response = probe_turn_response(profile)
        manoeuvre = replace(
            domain.manoeuvre, evidence_basis="conditional_simulation",
            source_reference="60 s MMG turn proxy, synthetic braking assumption retained",
            scenario_turn_radius_m=max(domain.manoeuvre.scenario_turn_radius_m, response.larger_m),
        )
        args.update(
            domain=replace(domain, manoeuvre=manoeuvre),
            own_id=name, route=RouteReference((start, end)),
            initial=ShipState(x_m=start[0], y_m=start[1], heading_rad=heading,
                              surge_mps=profile.nominal_speed_mps),
            water=replace(args["water"], raw_box_m=(-2000, -2000, 2500, 2500),
                          corridor=corridor),
            rollout_config=replace(args["rollout_config"],
                                   heading_offsets_rad=tuple(map(radians, (0, -10, -20, -35, 35)))),
        )
        specs.append(actor(SimulationSetup(**args), cfg.execution_steps, cfg.max_cycles,
                           fleet_sensor(clear_at={peer: release})))
    return tuple(specs)


def cases():
    d = dict(cargo.scenarios())
    slow = CargoDesign(**(d["large"].model_dump() | {"speed_mps": 2.5}))
    return {
        "mixed": (d["small"], d["large"], "head_on"),
        "loading": (d["light"], d["reference"], "head_on"),
        "crossing": (d["small"], d["large"], "crossing"),
        "overtaking": (d["small"], slow, "overtaking"),
    }


def summarize(specs, result, encounter):
    histories = {a.vessel_id: a for a in result.agents}
    a, b = histories["A"], histories["B"]
    synced = [p.time_s for p in a.executed] == [p.time_s for p in b.executed]
    passed = next((p.time_s for p, q in zip(a.executed, b.executed)
                   if p.state.x_m > q.state.x_m), None) if encounter == "head_on" else None
    released = next((c.start_s for c in result.cycles if all(
        not t.pending_ids and any(e.accepted for e in t.clearance) for t in c.agents)), None)
    metrics = []
    for spec in specs:
        s = spec.setup
        history = histories[s.own_id]
        p = s.profile
        points = [(pt.state.x_m, pt.state.y_m) for pt in history.executed]
        corridor = s.water.corridor
        margin = None
        if corridor:
            padding = (s.domain.hull.bounding_radius_m + s.water.additional_clearance_m
                       + s.rollout_config.position_error_bound_m)
            margin = corridor.margin_m(points, padding)
        # All fixture routes are axis aligned.
        axis = 0 if s.route.points_m[0][0] == s.route.points_m[1][0] else 1
        metrics.append({
            "id": s.own_id, "profile": p.profile_id, "vessel": p.vessel_id,
            "loading": p.navigation_geometry.loading_id, "mass_kg": p.loading.displacement_mass_kg,
            "draft_m": p.loading.draft_m, "length_m": s.domain.hull.length_overall_m,
            "nominal_speed_mps": p.nominal_speed_mps, "rpm": p.nominal_shaft_rate_rps*60,
            "turn_proxy_m": s.domain.manoeuvre.scenario_turn_radius_m,
            "peak_cross_track_m": max(abs(pt[axis]-points[0][axis]) for pt in points),
            "final_cross_track_m": history.final_cross_track_m, "padded_margin_m": margin,
            "phase": history.phase, "pending": history.pending_ids,
            "final_position_m": points[-1],
        })
    first = result.cycles[0].agents if result.cycles else ()
    roles = [t.encounters[0][2] for t in first if t.encounters]
    types = [t.encounters[0][1] for t in first if t.encounters]
    expected_types = (["crossing_give_way", "crossing_stand_on"] if encounter == "crossing"
                      else [encounter]*2)
    expected_roles = (["mutual_head_on"]*2 if encounter == "head_on"
                      else ["give_way", "stand_on"])
    ok = (synced and roles == expected_roles and types == expected_types
          and result.minimum_truth_gap_m > CONFIG.minimum_truth_hull_gap_m
          and all(m["padded_margin_m"] is None or m["padded_margin_m"] > 0 for m in metrics))
    if encounter == "head_on":
        ok = (ok and result.status == SimulationStatus.ROUTE_REJOINED
              and passed is not None and released is not None and released >= max(100, passed)
              and a.executed[-1].state.x_m > b.executed[-1].state.x_m
              and all(t.phase == Phase.REJOINED and not t.pending_ids
                      and not t.active_overtaking_ids for t in result.agents))
    else:
        ok = (ok and result.status == SimulationStatus.NO_ELIGIBLE and result.end_s == 0
              and result.event.vessel_id == "B" and first[1].rule_compatible_count > 0
              and first[1].traffic_conflicts_after_rules == first[1].rule_compatible_count)
    return {
        "encounter": encounter, "status": result.status, "end_s": result.end_s,
        "event": asdict(result.event) if result.event else None, "synchronized": synced,
        "minimum_committed_gap_m": result.minimum_truth_gap_m if result.end_s > 0 else None,
        "passed_at_s": passed, "bilateral_clearance_s": released,
        "initial_decisions": [{
            "id": t.vessel_id, "encounters": t.encounters, "candidate_count": t.candidate_count,
            "motion_static_rule_pass": t.rule_compatible_count,
            "traffic_conflicts_after_rules": t.traffic_conflicts_after_rules,
            "chosen": t.preferred_candidate_id,
        } for t in first],
        "agents": metrics, "matches": ok,
    }


def run_case(name):
    first, second, encounter = cases()[name]
    specs = pair(first, second, encounter)
    return summarize(specs, run_reciprocal_colav(specs, CONFIG), encounter)


def aggregate(results):
    completed = sum(x["status"] == SimulationStatus.ROUTE_REJOINED for x in results.values())
    return {"config": asdict(CONFIG), "completed": completed, "total": len(results),
            "completion_fraction": completed/len(results), "cases": results}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--json-out", type=Path)
    args = parser.parse_args()
    results = {}
    for name in cases():
        item = run_case(name)
        results[name] = item
        print(name, item["status"], item["end_s"], item["matches"], flush=True)
    report = aggregate(results)
    if args.json_out:
        args.json_out.parent.mkdir(parents=True, exist_ok=True)
        args.json_out.write_text(json.dumps(report, indent=2, allow_nan=False)+"\n")
    return 0 if all(x["matches"] for x in results.values()) else 1


if __name__ == "__main__":
    raise SystemExit(main())
