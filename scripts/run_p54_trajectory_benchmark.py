"""P5.4 research fixtures, using actual conditional cargo MMG rollouts."""

from __future__ import annotations

import argparse
import json
from dataclasses import replace
from math import pi, radians
from pathlib import Path

from shipnav.local_planner.colregs import (
    EncounterAssessor,
    EncounterConfig,
    EncounterVessel,
    NavigationContext,
    NavigationRegime,
    RiskEvidence,
    StandOnStage,
    VesselStatus,
    Visibility,
)
from shipnav.local_planner.dynamic_domain import (
    DomainPolicy,
    DomainScreenConfig,
    DynamicDomainProfile,
    ManoeuvringScenario,
    VesselPath,
)
from shipnav.local_planner.target_tracking import (
    MotionModel,
    Observation,
    TargetTracker,
    TrackingConfig,
)
from shipnav.local_planner.trajectory_planner import (
    Actuators,
    PlanningContact,
    PlanStatus,
    RankingWeights,
    ResearchLimits,
    RolloutConfig,
    RouteReference,
    RuleProxyConfig,
    StaticWater,
    plan_local_trajectories,
)
from shipnav.schemas.navigation import ShipState
from shipnav.schemas.vessel import HullEnvelope, VesselGeometry
from shipnav.ship_model.cargo_profiles import prepare_cargo_profile

SCOPE = NavigationRegime.INTERNATIONAL_OPEN_WATER
VISIBILITY = Visibility.IN_SIGHT
NORMAL = VesselStatus.ORDINARY_POWER_DRIVEN_UNDERWAY
ENCOUNTER_CONFIG = EncounterConfig(5, 0.2, 0.05, 10, 10, 10, 20, 2, 2)
TARGET_HULL = HullEnvelope(length_overall_m=35, maximum_beam_m=8, reference_offset_bound_m=0)


def fixture(root: Path, *, water_domain="seawater", h_over_t=None, horizon_s=100.0,
            profile_id=None, random_seed=20261210, sample_count=1, sample_index=0):
    key = profile_id or ("salt_fixture" if water_domain == "seawater" else "fresh_fixture")
    profile = prepare_cargo_profile(
        profile_id=key,
        design_basis=root/"data/reference_vessels/target_cargo_1000t_design_basis"/
        "design_envelope.yaml",
        dataset_path=root/"data/empirical_priors/yoshimura_2025_s1_s20_public_subset.csv",
        propeller_coefficient_path=root/"data/empirical_priors/wageningen_b_series_re2e6.csv",
        random_seed=random_seed, sample_count=sample_count, sample_index=sample_index,
        water_domain=water_domain, h_over_t=h_over_t,
    ).profile
    h = profile.loading
    geometry = VesselGeometry(
        vessel_id=profile.vessel_id, loading_id=key, basis="synthetic_test",
        source_reference="conditional hydrostatics; assumed fixture LOA and max beam",
        length_between_perpendiculars_m=h.lpp_m, length_overall_m=51.5,
        maximum_beam_m=9, hydrostatic_beam_m=h.hydrostatic_beam_m, draft_m=h.draft_m,
        displacement_mass_kg=h.displacement_mass_kg, water_density_kg_m3=h.water_density_kg_m3,
    )
    profile = replace(profile, navigation_geometry=geometry)
    return profile_fixture(profile, horizon_s)


def profile_fixture(profile, horizon_s):
    """Apply P5 synthetic water and controller assumptions to a prepared profile."""
    key = profile.profile_id
    loading = profile.navigation_geometry.loading_id
    manoeuvre = ManoeuvringScenario(
        key, loading, key, "synthetic illustrative deceleration and radius",
        "synthetic_test", 6, 0.5, 50,
    )
    domain = DynamicDomainProfile.from_vessel_profile(
        profile, reference_offset_bound_m=0, manoeuvre=manoeuvre,
        policy=DomainPolicy(0.10, 0.05, 0.2, 0.2, 1, 0.02),
    )
    limits = ResearchLimits(
        key, loading, key, "synthetic additional scenario limits; profile rudder upper bounds",
        radians(profile.rudder_max_deg), radians(profile.rudder_rate_deg_s),
        0.5*profile.nominal_shaft_rate_rps,
        1.1*profile.nominal_shaft_rate_rps, 0.2, 0.5, 6, 3, 0.5,
    )
    config = RolloutConfig(
        horizon_s, 1, horizon_s, 90, 0.8, 1.5, (0, -radians(35), radians(35)),
        (1, 0.8), 1, radians(1), 200, 12,
    )
    return dict(
        profile=profile, domain=domain, condition_id=key,
        initial=ShipState(x_m=0, y_m=0, heading_rad=0, surge_mps=profile.nominal_speed_mps),
        current=Actuators(0, profile.nominal_shaft_rate_rps),
        own_id="own", route=RouteReference(((0, 0), (1500, 0))),
        limits=limits, rollout_config=config,
        screen_config=DomainScreenConfig(horizon_s, 1, 5, 2, 1, 1e-8),
        rule_config=RuleProxyConfig(min(40, horizon_s), radians(8), 0.25, radians(3),
                                    0.2, 0.2, 2, radians(5), 10),
        weights=RankingWeights(100, 1, 1, 1, 0.2, 0.2, 0.2),
        water=StaticWater(key, loading, key, "synthetic water box only", 2,
                          raw_box_m=(-150, -450, 1800, 450)),
        now_s=0.0, traffic_snapshot_complete=True, zero_current_no_wind=True,
        navigation_regime=SCOPE, visibility=VISIBILITY, own_status=NORMAL,
    )


def contact(args, name, position, velocity, heading, *, risk=RiskEvidence.NOMINAL_CLEAR_ONLY,
            stage=StandOnStage.INITIAL, status=NORMAL, error=2):
    config = args["rollout_config"]
    tracker = TargetTracker(TrackingConfig(5, config.horizon_s+5, 5, 0.1, 0.3, 0))
    tracker.ingest(Observation(name, 0, position, velocity, TARGET_HULL), received_at_s=0)
    prediction = tracker.predict(name, now_s=0, offsets_s=config.offsets_s, model=MotionModel.CV)
    count = len(prediction.points)
    path = VesselPath.from_prediction(
        prediction, headings_rad=(heading,)*count, heading_error_bounds_rad=(radians(1),)*count,
        position_error_bounds_m=(error,)*count,
    )
    return PlanningContact(
        EncounterVessel(name, position, velocity, heading, 0, status), path,
        NavigationContext(SCOPE, VISIBILITY, risk, stage),
    )


def evaluate(args, contacts=(), **overrides):
    return plan_local_trajectories(
        **(args | overrides), contacts=contacts, assessor=EncounterAssessor(ENCOUNTER_CONFIG),
    )


def compact_plan(plan) -> dict:
    return {
        "profile": plan.profile_id, "status": plan.status, "preferred": plan.preferred_candidate_id,
        "ranked": plan.ranked_candidate_ids,
        "encounters": [{"id": a.target_id, "type": a.encounter,
                        "responsibility": a.own_responsibility, "review": a.review_required}
                       for a in plan.encounters.assessments],
        "candidates": [{
            "id": c.intent.candidate_id, "status": c.status, "reason": c.reason,
            "heading_offset_rad": c.intent.heading_offset_rad,
            "shaft_factor": c.intent.shaft_factor,
            "motion": c.motion_gate.reason, "static": c.static_gate.reason,
            "traffic": [{"target": r.target_id, "status": r.status,
                         "gap_bound_m": r.expanded_own_domain.minimum_axis_gap_bound_m}
                        for r in c.traffic],
            "rules": [{"target": r.target_id, "status": r.result.status, "reason": r.result.reason}
                      for r in c.rule_gates],
            "ranking_score": None if c.metrics is None else c.metrics.score,
            "final_position_m": None if not c.rollout else
            (c.rollout[-1].state.x_m, c.rollout[-1].state.y_m),
        } for c in plan.candidates],
    }


def run_benchmark(root: Path) -> dict:
    args = fixture(root)
    # Every scene is a synthetic finite-horizon test, not a trial or recommendation.
    head = contact(args, "head", (720, 0), (-4.5, 0), pi)
    cross = contact(args, "cross", (330, -330), (0, 4.5), pi/2)
    multi = contact(args, "distant", (1000, 300), (5, 0), 0,
                    risk=RiskEvidence.INDEPENDENTLY_ASSESSED_NO_RISK)
    second = contact(args, "second_head", (760, 15), (-4.5, 0), pi)
    stand = contact(args, "stand", (330, 330), (0, -4.5), -pi/2)
    overtake = contact(args, "slow", (230, 0), (2, 0), 0)
    immediate = contact(args, "immediate", (12, 0), (-4.5, 0), pi)
    missing = contact(args, "unknown", (1000, 300), (5, 0), 0, error=None)
    fresh = fixture(root, water_domain="freshwater", h_over_t=1.2, horizon_s=20)
    cases = (
        ("no_traffic", evaluate(args), PlanStatus.RANKED),
        ("head_on", evaluate(args, (head,)), PlanStatus.RANKED),
        ("crossing", evaluate(args, (cross,)), PlanStatus.RANKED),
        ("head_on_plus_independently_clear", evaluate(args, (head, multi)), PlanStatus.RANKED),
        ("two_active_head_on", evaluate(args, (head, second)), PlanStatus.REVIEW),
        ("initial_stand_on", evaluate(args, (stand,)), PlanStatus.NO_ELIGIBLE),
        ("overtaking", evaluate(args, (overtake,)), PlanStatus.RANKED),
        ("initial_intrusion", evaluate(args, (immediate,)), PlanStatus.NO_ELIGIBLE),
        ("missing_uncertainty", evaluate(args, (missing,)), PlanStatus.REVIEW),
        ("missing_water_evidence", evaluate(args, water=None), PlanStatus.REVIEW),
        ("scope_unknown", evaluate(args, navigation_regime=NavigationRegime.UNKNOWN),
         PlanStatus.REVIEW),
        ("freshwater_shallow_resistance_no_traffic", evaluate(fresh), PlanStatus.RANKED),
    )
    rows = []
    for name, plan, expected in cases:
        rows.append({"scenario": name, "expected": expected, "matches": plan.status == expected,
                     **compact_plan(plan)})
    return {"status": "conditional_mmg_synthetic_candidate_fixtures_not_navigation_validation",
            "case_count": len(rows), "matched_cases": sum(r["matches"] for r in rows),
            "cases": rows}


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--json-out", type=Path)
    args = parser.parse_args()
    data = run_benchmark(Path(__file__).resolve().parents[1])
    output = json.dumps(data, indent=2, allow_nan=False) + "\n"
    if args.json_out:
        args.json_out.write_text(output, encoding="utf-8")
    else:
        print(output, end="")
    return 0 if data["matched_cases"] == data["case_count"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
