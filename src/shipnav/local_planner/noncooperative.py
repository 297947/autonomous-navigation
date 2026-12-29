"""Additional independent target scenarios for offline CV-based planning."""

from dataclasses import dataclass, replace
from math import isfinite, pi

from shipnav.local_planner.dynamic_domain import VesselPath, screen_dynamic_domains
from shipnav.local_planner.target_tracking import _transition
from shipnav.local_planner.traffic_screen import ScreenStatus
from shipnav.local_planner.trajectory_planner import (
    CandidateStatus,
    PlanStatus,
    _vessel_path,
)


@dataclass(frozen=True)
class ManeuverEnvelope:
    turn_rad: float
    ramp_s: float
    speed_loss_fraction: float

    def __post_init__(self):
        if (not 0 < self.turn_rad < pi/2 or not isfinite(self.ramp_s)
                or self.ramp_s <= 0 or not 0 < self.speed_loss_fraction < 1):
            raise ValueError("require bounded turn, finite ramp and fractional slowdown")


def alternatives(path: VesselPath, cfg: ManeuverEnvelope) -> tuple[VesselPath, ...]:
    """Sample two finite CTRV turns and a separate constant-deceleration branch."""
    first = path.states[0]
    x, y = first.position_m
    u, v = first.ground_velocity_mps
    paths = []
    for angle in (-cfg.turn_rad, cfg.turn_rad, 0.0):
        states = []
        for sample in path.states:
            dt = sample.time_s-first.time_s
            t = min(dt, cfg.ramp_s)
            if angle:
                a, b, vx, vy = _transition(t, angle/cfg.ramp_s) @ (x, y, u, v)
            else:
                loss = cfg.speed_loss_fraction*t/cfg.ramp_s
                a, b = x+u*t*(1-loss/2), y+v*t*(1-loss/2)
                vx, vy = u*(1-loss), v*(1-loss)
            heading = (None if first.heading_rad is None else
                       first.heading_rad+angle*t/cfg.ramp_s)
            states.append(replace(
                sample, position_m=(a+vx*(dt-t), b+vy*(dt-t)),
                ground_velocity_mps=(vx, vy), heading_rad=heading,
            ))
        paths.append(replace(path, states=tuple(states)))
    return tuple(paths)


def _screens(candidate, setup, scenarios, now):
    own = _vessel_path(candidate.rollout, setup.own_id, setup.domain, setup.rollout_config, now)
    return tuple(
        screen for targets in scenarios for screen in screen_dynamic_domains(
            own=own, targets=targets, domain=setup.domain, condition_id=setup.condition_id,
            now_s=now, config=setup.screen_config,
        )
    )


def hold_clear(plan, setup, contact, now, envelope):
    """Release also requires every hold scenario clear for this peer."""
    hold = next(c for c in plan.candidates if c.intent.hold_current)
    scenarios = [(path,) for path in alternatives(contact.path, envelope)]
    checks = _screens(hold, setup, scenarios, now)
    return len(checks) == 3 and all(
        screen.status == ScreenStatus.NO_NOMINAL_CONFLICT for screen in checks
    )


def select_independent(plan, setup, contacts, now, envelope):
    """Keep the best CV-ranked action passing every additional traffic screen."""
    if plan.status != PlanStatus.RANKED or not contacts:
        return plan
    paths = [alternatives(c.path, envelope) for c in contacts]
    scenarios = tuple(zip(*paths, strict=True))
    candidates = {c.intent.candidate_id: c for c in plan.candidates}
    accepted = []
    uncertain = False
    for key in plan.ranked_candidate_ids:
        candidate = candidates[key]
        checks = _screens(candidate, setup, scenarios, now)
        unknown = len(checks) != 3*len(contacts) or any(
            c.status == ScreenStatus.UNKNOWN for c in checks
        )
        if unknown or any(c.status != ScreenStatus.NO_NOMINAL_CONFLICT for c in checks):
            uncertain |= unknown
            candidates[key] = replace(
                candidate, status=CandidateStatus.REVIEW if unknown else CandidateStatus.BLOCKED,
                metrics=None, reason="additional_target_scenario_veto",
            )
        else:
            accepted.append(key)
    status = PlanStatus.REVIEW if uncertain else PlanStatus.NO_ELIGIBLE
    return replace(
        plan, status=PlanStatus.RANKED if accepted else status,
        candidates=tuple(candidates.values()), ranked_candidate_ids=tuple(accepted),
        preferred_candidate_id=accepted[0] if accepted else None,
        reason="independent_scenarios_passed" if accepted else "no_robust_candidate",
    )
