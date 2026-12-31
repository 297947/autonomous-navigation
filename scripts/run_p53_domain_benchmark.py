"""Reproducible P5.3 conditional geometry and model-interface fixtures."""

from __future__ import annotations

import argparse
import json
from dataclasses import asdict, replace
from math import cos, pi, sin
from pathlib import Path

from shipnav.local_planner.dynamic_domain import (
    DomainPolicy,
    DomainScreenConfig,
    DomainState,
    DynamicDomainProfile,
    ManoeuvringScenario,
    VesselPath,
    screen_dynamic_domains,
)
from shipnav.local_planner.target_tracking import (
    MotionModel,
    Observation,
    TargetTracker,
    TrackingConfig,
)
from shipnav.local_planner.traffic_screen import ScreenStatus, TimedTarget, screen_traffic
from shipnav.schemas.navigation import ShipState, TargetShipState
from shipnav.schemas.vessel import HullEnvelope, VesselGeometry
from shipnav.ship_model.cargo_profiles import prepare_cargo_profile
from shipnav.ship_model.model_factory import create_dynamics_model

POLICY = DomainPolicy(0.25, 0.1, 0.25, 0.5, 2, 0.05)
CONFIG = DomainScreenConfig(10, 10, 5, 2, 2, 1e-8)
CLEAR = ScreenStatus.NO_NOMINAL_CONFLICT
POTENTIAL = ScreenStatus.POTENTIAL_CONFLICT
UNKNOWN = ScreenStatus.UNKNOWN
TARGET_HULL = HullEnvelope(length_overall_m=20, maximum_beam_m=6,
                           reference_offset_bound_m=0)


def fixture_domain() -> DynamicDomainProfile:
    geom = VesselGeometry(
        vessel_id="synthetic_cargo", loading_id="synthetic", source_reference="synthetic fixture",
        basis="synthetic_test", length_between_perpendiculars_m=36, length_overall_m=40,
        maximum_beam_m=8, hydrostatic_beam_m=8, draft_m=2.5, displacement_mass_kg=500_000,
        water_density_kg_m3=1000,
    )
    manoeuvre = ManoeuvringScenario("fixture", "synthetic", "calm", "synthetic fixture",
                                    "synthetic_test", 8, 0.5, 40)
    return DynamicDomainProfile("fixture", geom, 0, manoeuvre, POLICY)


def make_path(tid, hull, start, velocity, heading, *, profile_id=None,
              covariance=None, error=0, heading_error=0):
    return VesselPath(tid, 0, hull, tuple(
        DomainState(t, (start[0]+velocity[0]*t, start[1]+velocity[1]*t), velocity,
                    heading, covariance, error, heading_error)
        for t in (0, 10)
    ), profile_id)


def cargo_integration(root: Path) -> list[dict]:
    """Existing conditional MMG backend, with explicit synthetic domain inputs."""
    args = dict(
        design_basis=root/"data/reference_vessels/target_cargo_1000t_design_basis"/
        "design_envelope.yaml",
        dataset_path=root/"data/empirical_priors/yoshimura_2025_s1_s20_public_subset.csv",
        propeller_coefficient_path=root/"data/empirical_priors/wageningen_b_series_re2e6.csv",
        sample_count=1, sample_index=0, random_seed=20261210,
    )
    output = []
    for key, water, ht, deceleration in (
        ("salt_fixture", "seawater", None, 0.5),
        ("fresh_shallow_fixture", "freshwater", 1.2, 0.3),
    ):
        p = prepare_cargo_profile(**args, profile_id=key, water_domain=water, h_over_t=ht).profile
        hydro = p.loading
        geometry = VesselGeometry(
            vessel_id=p.vessel_id, loading_id=key, basis="synthetic_test",
            source_reference="conditional hydrostatics and assumed fixture LOA/max breadth",
            length_between_perpendiculars_m=hydro.lpp_m, length_overall_m=51.5,
            maximum_beam_m=9, hydrostatic_beam_m=hydro.hydrostatic_beam_m, draft_m=hydro.draft_m,
            displacement_mass_kg=hydro.displacement_mass_kg,
            water_density_kg_m3=hydro.water_density_kg_m3,
        )
        scenario = ManoeuvringScenario(key, key, key, "synthetic sensitivity only",
                                      "synthetic_test", 6, deceleration, 50)
        d = DynamicDomainProfile.from_vessel_profile(replace(p, navigation_geometry=geometry),
                                                     reference_offset_bound_m=0,
                                                     manoeuvre=scenario, policy=POLICY)
        model = create_dynamics_model(p)
        state = ShipState(x_m=0, y_m=0, heading_rad=0, surge_mps=p.nominal_speed_mps)
        poses = []
        for step in range(11):
            if step in (0, 10):
                c, s = cos(state.heading_rad), sin(state.heading_rad)
                ground = (c*state.surge_mps-s*state.sway_mps,
                          s*state.surge_mps+c*state.sway_mps)
                poses.append(DomainState.from_ship_state(
                    state, time_s=step, ground_velocity_mps=ground,
                    position_error_bound_m=0, heading_error_bound_rad=0,
                ))
            if step < 10:
                state = model.step(state, 0.0, p.nominal_shaft_rate_rps, 1.0)
        own = VesselPath("own", 0, d.hull, tuple(poses), key)
        target = make_path("distant", TARGET_HULL, (0, 400), (5, 0), 0)
        r, = screen_dynamic_domains(own=own, targets=(target,), domain=d, condition_id=key,
                                    now_s=0, config=CONFIG)
        output.append({
            "profile_id": key, "water_domain": water, "resistance_h_over_t": ht,
            "draft_m": geometry.draft_m, "water_density_kg_m3": geometry.water_density_kg_m3,
            "assumed_loa_m": geometry.length_overall_m, "assumed_maximum_beam_m": 9,
            "synthetic_braking_deceleration_mps2": deceleration,
            "synthetic_turn_radius_m": scenario.scenario_turn_radius_m,
            "speed_mps": p.nominal_speed_mps,
            "fore_extent_m": d.extents(p.nominal_speed_mps, condition_id=key).fore_m,
            "mmg_final_position_m": poses[-1].position_m,
            "fixture_expected_clear": r.status == CLEAR,
        })
    return output


def run_benchmark(root: Path) -> dict:
    d = fixture_domain()
    own = make_path("own", d.hull, (0, 0), (5, 0), 0, profile_id=d.profile_id)
    parallel = make_path("parallel", TARGET_HULL, (0, 17), (5, 0), 0)
    uncertain = make_path("uncertain", TARGET_HULL, (0, 17), (5, 0), 0,
                          covariance=((9, 0), (0, 1)), error=2)
    no_heading = make_path("no_heading", TARGET_HULL, (0, 17), (5, 0), None)
    no_error = make_path("no_error", TARGET_HULL, (0, 300), (5, 0), 0, error=None)
    crossing = make_path("crossing", TARGET_HULL, (25, -25), (0, 5), pi/2)
    cases = [
        (parallel, CLEAR, CLEAR, CLEAR),
        (uncertain, CLEAR, CLEAR, POTENTIAL),
        (no_heading, CLEAR, POTENTIAL, POTENTIAL),
        (no_error, CLEAR, CLEAR, UNKNOWN),
        (crossing, POTENTIAL, POTENTIAL, POTENTIAL),
        (replace(parallel, vessel_id="missing_hull", hull=None), UNKNOWN, UNKNOWN, UNKNOWN),
        (replace(parallel, vessel_id="stale", observed_at_s=-6), UNKNOWN, UNKNOWN, UNKNOWN),
        (make_path("ahead", TARGET_HULL, (62, 0), (5, 0), 0), CLEAR, POTENTIAL, POTENTIAL),
        (make_path("astern", TARGET_HULL, (-62, 0), (5, 0), 0), CLEAR, CLEAR, CLEAR),
    ]
    # Actual P5.1 tracker output; heading comes from explicit independent fixture.
    tracker = TargetTracker(TrackingConfig(5, 30, 5, 0.1, 0.2, 0))
    tracker.ingest(Observation("p51_cv", 0, (0, 50), (5, 0), TARGET_HULL), received_at_s=0)
    prediction = tracker.predict("p51_cv", now_s=0, offsets_s=(0, 10), model=MotionModel.CV)
    cases.append((VesselPath.from_prediction(
        prediction, headings_rad=(0, 0), heading_error_bounds_rad=(0, 0),
        position_error_bounds_m=(0, 0),
    ), CLEAR, CLEAR, CLEAR))
    results = screen_dynamic_domains(
        own=own, targets=tuple(c[0] for c in cases), domain=d, condition_id="calm",
        now_s=0, config=CONFIG,
    )
    rows = []
    for (target, h, n, e), report in zip(cases, results):
        expected = [h, n, e]
        actual = [report.hull.status, report.own_domain.status, report.expanded_own_domain.status]
        rows.append({
            "case": target.vessel_id, "expected": expected, "actual": actual,
            "matches": expected == actual, "screen": asdict(report), "combined": report.status,
        })
    # Existing P5.0 circular screen compared with oriented rectangle result.
    old, = screen_traffic(
        own_position_m=(0, 0), own_ground_velocity_mps=(5, 0), own_envelope=d.hull,
        targets=(TimedTarget(TargetShipState(
            target_id="parallel", x_m=0, y_m=17, velocity_x_mps=5, velocity_y_mps=0,
            heading_rad=0,
        ), 0, TARGET_HULL),), now_s=0, horizon_s=10, max_target_age_s=5,
        additional_clearance_m=0,
    )
    cargo = cargo_integration(root)
    return {
        "status": "synthetic_and_conditional_model_fixtures_not_operational_validation",
        "policy": asdict(POLICY), "configuration": asdict(CONFIG),
        "case_count": len(rows), "matched_cases": sum(r["matches"] for r in rows),
        "cases": rows,
        "parallel_comparison": {
            "p50_circle_status": old.status, "oriented_hull_status": results[0].hull.status,
            "oriented_hull_axis_gap_m": results[0].hull.minimum_axis_gap_bound_m,
        },
        "speed_sizing": [{"speed_mps": v, **asdict(d.extents(v, condition_id="calm"))}
                         for v in (2, 4, 6)],
        "conditional_cargo_model_interface": cargo,
    }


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
    return 0 if (
        data["matched_cases"] == data["case_count"]
        and all(c["fixture_expected_clear"] for c in data["conditional_cargo_model_interface"])
    ) else 1


if __name__ == "__main__":
    raise SystemExit(main())
