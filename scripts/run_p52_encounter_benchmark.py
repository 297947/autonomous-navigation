"""Synthetic P5.2 encounter smoke cases using the P5 nominal screen."""

from __future__ import annotations

import argparse
import json
from dataclasses import asdict, replace
from math import pi
from pathlib import Path

from shipnav.local_planner.colregs import (
    EncounterAssessor,
    EncounterConfig,
    EncounterContact,
    EncounterType,
    EncounterVessel,
    NavigationContext,
    NavigationRegime,
    RiskEvidence,
    StandOnStage,
    VesselStatus,
    Visibility,
    risk_evidence_from_screen,
)
from shipnav.local_planner.traffic_screen import TimedTarget, screen_traffic
from shipnav.schemas.navigation import TargetShipState
from shipnav.schemas.vessel import HullEnvelope

CONFIG = EncounterConfig(10, 0.2, 0.05, 10, 10, 10, 20, 2, 2)
NORMAL = VesselStatus.ORDINARY_POWER_DRIVEN_UNDERWAY
BASE = NavigationContext(NavigationRegime.INTERNATIONAL_OPEN_WATER, Visibility.IN_SIGHT,
                         RiskEvidence.DOUBT, StandOnStage.INITIAL)
OWN = EncounterVessel("own", (0, 0), (5, 0), 0, 0, NORMAL)
HULL = HullEnvelope(length_overall_m=30, maximum_beam_m=8, reference_offset_bound_m=0)


def run_benchmark() -> dict:
    scenarios = (
        ("head_on", 100, 0, -5, 0, pi, 0, True, BASE, EncounterType.HEAD_ON),
        ("cross_starboard", 50, -50, 0, 5, pi/2, 0, True, BASE, EncounterType.CROSSING_GIVE_WAY),
        ("cross_port", 50, 50, 0, -5, -pi/2, 0, True, BASE, EncounterType.CROSSING_STAND_ON),
        ("own_overtakes", 80, 0, 2, 0, 0, 0, True, BASE, EncounterType.OVERTAKING),
        ("target_overtakes", -60, 0, 8, 0, 0, 0, True, BASE, EncounterType.OVERTAKING),
        ("missing_heading", 100, 0, -5, 0, None, 0, True, BASE, EncounterType.UNCLASSIFIED),
        ("stale", 100, 0, -5, 0, pi, -11, True, BASE, EncounterType.UNCLASSIFIED),
        ("nominal_clear", 1000, 0, -5, 0, pi, 0, True, BASE, EncounterType.UNCLASSIFIED),
        ("missing_envelope_doubt", 100, 0, -5, 0, pi, 0, False, BASE, EncounterType.HEAD_ON),
        ("restricted_visibility", 100, 0, -5, 0, pi, 0, True,
         replace(BASE, visibility=Visibility.NOT_IN_SIGHT_RESTRICTED), EncounterType.UNCLASSIFIED),
        ("narrow_channel", 100, 0, -5, 0, pi, 0, True,
         replace(BASE, regime=NavigationRegime.NARROW_CHANNEL), EncounterType.UNCLASSIFIED),
    )
    rows, contacts = [], []
    assessor = EncounterAssessor(CONFIG)
    for name, x, y, vx, vy, heading, stamp, envelope, ctx, expected in scenarios:
        target = TimedTarget(TargetShipState(
            target_id=name, x_m=x, y_m=y, velocity_x_mps=vx, velocity_y_mps=vy,
            heading_rad=heading,
        ), stamp, HULL if envelope else None)
        screen, = screen_traffic(own_position_m=OWN.position_m,
                                 own_ground_velocity_mps=OWN.ground_velocity_mps,
                                 own_envelope=HULL, targets=(target,), now_s=0,
                                 horizon_s=30, max_target_age_s=10, additional_clearance_m=0)
        ctx = replace(ctx, risk=risk_evidence_from_screen(screen.status))
        contact = EncounterContact(EncounterVessel.from_timed_target(target, status=NORMAL), ctx)
        r = assessor.assess(OWN, contact.target, ctx, now_s=0)
        rows.append(dict(scenario=name, screen_status=screen.status, expected=expected,
                         actual=r.encounter, responsibility=r.own_responsibility,
                         rules=r.applicable_rules, reason=r.reason,
                         review_required=r.review_required, matches=r.encounter == expected))
        if name in ("head_on", "cross_starboard", "cross_port"):
            contacts.append(contact)
    multi = EncounterAssessor(CONFIG).assess_all(OWN, contacts, now_s=0)
    return {
        "status": "synthetic_fixture_checks_not_real_navigation_validation",
        "configuration": asdict(CONFIG),
        "cases": rows,
        "matched_cases": sum(r["matches"] for r in rows),
        "case_count": len(rows),
        "multi_target": {
            "give_way_to": multi.own_give_way_to,
            "stand_on_against": multi.own_stand_on_against,
            "mutual_head_on_with": multi.mutual_head_on_with,
            "mixed_pairwise_duties": multi.mixed_pairwise_duties,
            "requires_joint_review": multi.requires_joint_review,
        },
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--json-out", type=Path)
    args = parser.parse_args()
    report = run_benchmark()
    output = json.dumps(report, indent=2, allow_nan=False) + "\n"
    if args.json_out:
        args.json_out.write_text(output, encoding="utf-8")
    else:
        print(output, end="")
    return 0 if report["matched_cases"] == report["case_count"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
