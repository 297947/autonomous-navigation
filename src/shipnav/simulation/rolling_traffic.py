"""Offline servo tracking of robust P5 guides with full scenario replay."""

from math import isclose

import numpy as np

from shipnav.global_planner.route_tracking import wrap_angle_rad
from shipnav.local_planner import trajectory_planner as tp
from shipnav.local_planner.nmpc_tracking import TrackingExperiment
from shipnav.local_planner.nmpc_traffic import verify
from shipnav.local_planner.noncooperative import alternatives
from shipnav.ship_model.servo_mmg import numeric_step
from shipnav.simulation.recovery import NoVerifiedPreview


def pair(c):
    return np.array([c.rudder_rad, c.shaft_rps])


class RollingTraffic:
    def __init__(self, setup, response, *, channel=None, protection=None):
        self.protection = protection
        self.last_observation = None
        self.degraded = False
        self.require_seed_reserve = True
        self.response = response
        self.solver = TrackingExperiment(
            setup.profile,
            setup.limits,
            steps=12,
            timed_route=True,
            guided=True,
            response=response,
            channel=channel,
            timeout_s=protection.primary_timeout_s if protection else None,
        )
        self.log = []
        self.follow_only = False
        self.long_preview = False
        self.adaptive_preview = False
        self.previous_preview = None
        self.hybrid_width_m = None
        self.channel = channel
        self.lateral_started = False

    def replay(self, model, state, current, command, expected, limits):
        x, actual = numeric_step(model, state, pair(current), pair(command), self.response, limits)
        if not all(
            isclose(a, b, rel_tol=0, abs_tol=1e-12)
            for a, b in zip(actual, pair(expected), strict=True)
        ):
            raise ValueError("servo replay discrepancy")
        return x

    def track(self, a, plan, contacts, envelope, prefix):
        if (
            len(contacts) != 1
            or envelope is None
            or a.rollout_config.step_s != 1
            or not 1 <= prefix <= 12
            or len(a.rollout_config.offsets_s) < 13
        ):
            raise ValueError("requires one contact, CV envelope and one-second steps")
        (assessment,) = plan.encounters.assessments
        path = contacts[0].path
        paths = (path, *alternatives(path, envelope))
        row = dict(time_s=a.now_s, rejected=[])
        self.log.append(row)
        if self.protection:
            from shipnav.simulation.fallback import select as guarded_select

            if prefix != 1:
                raise ValueError("protected simulation requires a single step")
            return guarded_select(self, a, plan, paths, row)
        if self.hybrid_width_m is not None:
            from shipnav.simulation.hybrid_traffic import select

            return select(self, a, plan, paths, row, prefix=prefix)
        if self.follow_only:
            from shipnav.simulation.following import follow

            return follow(a, self.solver.model, self.response, plan, paths, row)
        for key in plan.ranked_candidate_ids:
            candidate = next(c for c in plan.candidates if c.intent.candidate_id == key)
            try:
                points, commands = self.propose(a, candidate.rollout)
                gaps = verify(a, points, assessment, paths)
                if self.require_seed_reserve and min(gaps) < min(
                    verify(a, candidate.rollout, assessment, paths)
                ):
                    raise ValueError("below seed reserve")
            except (ArithmeticError, RuntimeError, ValueError) as exc:
                row["rejected"].append([key, str(exc).splitlines()[-1]])
                continue
            row.update(guide=key, min_gap_m=min(gaps))
            return candidate, points, commands
        raise NoVerifiedPreview("no verified servo preview")

    def propose(self, a, guide):
        ref = [(p.state.x_m, p.state.y_m, p.state.heading_rad) for p in guide[1:13]]
        preview = self.solver.preview(
            a.initial, a.current, reference=ref, guide=[pair(p.actuators) for p in guide[1:13]]
        )
        points = [guide[0]]
        for i, (state, actual) in enumerate(preview, 1):
            points.append(tp.RolloutPoint(a.now_s + i, state, tp._ground(state), actual))
        # Conditional tail only. No tail command is ever committed.
        cap = self.response.peak_change(a.limits) * (1 - 1e-10)
        for i in range(13, len(guide)):
            last = points[-1]
            desired = pair(guide[i].actuators)
            error = wrap_angle_rad(guide[i - 1].state.heading_rad - last.state.heading_rad)
            desired[0] += a.rollout_config.heading_kp * error
            desired[0] = np.clip(desired[0], -a.limits.rudder_max_rad, a.limits.rudder_max_rad)
            current = pair(last.actuators)
            command = current + np.clip((desired - current) / self.response.gain(1), -cap, cap)
            command = np.clip(
                command,
                [-a.limits.rudder_max_rad, a.limits.shaft_min_rps],
                [a.limits.rudder_max_rad, a.limits.shaft_max_rps],
            )
            if self.response.saturated:
                command = desired
            state, values = numeric_step(
                self.solver.model, last.state, current, command, self.response, a.limits
            )
            points.append(
                tp.RolloutPoint(a.now_s + i, state, tp._ground(state), tp.Actuators(*values))
            )
        return tuple(points), self.solver.commands
