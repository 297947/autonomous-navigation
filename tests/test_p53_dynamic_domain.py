"""P5.3 geometry/uncertainty/condition tests on synthetic scenario inputs."""

import math
import random
import unittest
from dataclasses import replace
from pathlib import Path

from shipnav.local_planner.colregs import RiskEvidence, risk_evidence_from_screen
from shipnav.local_planner.dynamic_domain import (
    BodyExtents,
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
from shipnav.local_planner.traffic_screen import ScreenStatus
from shipnav.schemas.navigation import ShipState
from shipnav.schemas.vessel import HullEnvelope, VesselGeometry
from shipnav.ship_model.cargo_profiles import prepare_cargo_profile
from shipnav.ship_model.model_factory import create_dynamics_model

CONFIG = DomainScreenConfig(10, 10, 5, 2, 2, 1e-8)
POLICY = DomainPolicy(0.25, 0.1, 0.25, 0.5, 2, 0.05)
GEOMETRY = VesselGeometry(
    vessel_id="cargo", loading_id="synthetic", source_reference="synthetic geometry",
    basis="synthetic_test", length_between_perpendiculars_m=36, length_overall_m=40,
    maximum_beam_m=8, hydrostatic_beam_m=8, draft_m=2.5, displacement_mass_kg=500_000,
    water_density_kg_m3=1000,
)
MANOEUVRE = ManoeuvringScenario("profile", "synthetic", "calm",
                               "synthetic manoeuvre fixture", "synthetic_test", 8, 0.5, 40)
DOMAIN = DynamicDomainProfile("profile", GEOMETRY, 0, MANOEUVRE, POLICY)
TARGET_HULL = HullEnvelope(length_overall_m=20, maximum_beam_m=6,
                           reference_offset_bound_m=0)


def path(tid, *, start=(0, 0), speed=(5, 0), heading=0, end_heading=None,
         hull=TARGET_HULL, profile=None, covariance=None, pos_error=0, heading_error=0):
    states = tuple(
        DomainState(t, (start[0]+speed[0]*t, start[1]+speed[1]*t), speed,
                    heading if t == 0 or end_heading is None else end_heading,
                    covariance, pos_error, heading_error)
        for t in (0, 10)
    )
    return VesselPath(tid, 0, hull, states, profile)


def own_path(**kwargs):
    return path("own", **({"hull": DOMAIN.hull, "profile": DOMAIN.profile_id} | kwargs))


def screen(own, *targets, domain=DOMAIN, condition="calm", config=CONFIG):
    return screen_dynamic_domains(own=own, targets=targets, domain=domain,
                                  condition_id=condition, now_s=0, config=config)


class DynamicDomainTests(unittest.TestCase):
    def test_profile_speed_manoeuvre_and_asymmetry(self):
        a, b = (DOMAIN.extents(v, condition_id="calm") for v in (2, 6))
        self.assertGreater(b.fore_m, a.fore_m)
        self.assertEqual(a.aft_m, b.aft_m)
        self.assertGreater(a.starboard_m, a.port_m)
        slow_braking = replace(DOMAIN, manoeuvre=replace(
            MANOEUVRE, scenario_braking_deceleration_mps2=0.25))
        self.assertGreater(slow_braking.extents(6, condition_id="calm").fore_m, b.fore_m)
        larger_turn = replace(DOMAIN, manoeuvre=replace(MANOEUVRE, scenario_turn_radius_m=80))
        self.assertGreater(larger_turn.extents(6, condition_id="calm").port_m, b.port_m)
        self.assertEqual(BodyExtents.hull(DOMAIN.hull).fore_m, 20)
        self.assertAlmostEqual(b.fore_m, 20+10+12+36)

    def test_geometry_changes_domain_not_fixed_ship(self):
        large = VesselGeometry(**(GEOMETRY.model_dump() | {
            "vessel_id": "larger_cargo", "loading_id": "larger_synthetic",
            "length_between_perpendiculars_m": 45, "length_overall_m": 50,
            "maximum_beam_m": 10, "hydrostatic_beam_m": 10,
        }))
        big = DynamicDomainProfile(
            "larger_profile", large, 0,
            replace(MANOEUVRE, profile_id="larger_profile", loading_id="larger_synthetic"),
            POLICY,
        )
        a, b = (d.extents(5, condition_id="calm") for d in (DOMAIN, big))
        self.assertGreater(b.fore_m, a.fore_m)
        self.assertGreater(b.port_m, a.port_m)
        self.assertGreater(big.hull.bounding_radius_m, DOMAIN.hull.bounding_radius_m)

    def test_oriented_parallel_pass_vs_circle(self):
        own = own_path()
        target = path("target", start=(0, 17))
        result, = screen(own, target)
        self.assertLess(17, DOMAIN.hull.bounding_radius_m+TARGET_HULL.bounding_radius_m)
        self.assertEqual(result.hull.status, ScreenStatus.NO_NOMINAL_CONFLICT)
        self.assertEqual(result.own_domain.status, ScreenStatus.NO_NOMINAL_CONFLICT)
        self.assertEqual(result.status, ScreenStatus.NO_NOMINAL_CONFLICT)
        self.assertAlmostEqual(result.hull.minimum_axis_gap_bound_m, 10)
        self.assertAlmostEqual(result.own_domain.minimum_axis_gap_bound_m, 6)

    def test_missing_heading_falls_back_never_uses_cog(self):
        target = path("target", start=(0, 17), heading=None)
        result, = screen(own_path(), target)
        self.assertGreater(result.hull.circular_fallback_segments, 0)
        self.assertEqual(result.own_domain.status, ScreenStatus.POTENTIAL_CONFLICT)
        target_far = path("far", start=(0, 300), heading=None)
        far, = screen(own_path(), target_far)
        self.assertEqual(far.status, ScreenStatus.NO_NOMINAL_CONFLICT)
        self.assertEqual(far.own_domain.circular_fallback_segments, 1)

    def test_unknown_heading_uncertainty_uses_circle_only_for_expanded(self):
        target = path("target", start=(0, 17), heading_error=None)
        r, = screen(own_path(), target)
        self.assertEqual(r.own_domain.status, ScreenStatus.NO_NOMINAL_CONFLICT)
        self.assertEqual(r.expanded_own_domain.status, ScreenStatus.POTENTIAL_CONFLICT)
        self.assertEqual(r.expanded_own_domain.circular_fallback_segments, 1)

    def test_position_uncertainty_changes_clear_to_potential(self):
        target = path("target", start=(0, 17), covariance=((9, 0), (0, 1)), pos_error=1)
        r, = screen(own_path(pos_error=1), target)
        self.assertEqual(r.own_domain.status, ScreenStatus.NO_NOMINAL_CONFLICT)
        self.assertEqual(r.expanded_own_domain.status, ScreenStatus.POTENTIAL_CONFLICT)
        self.assertAlmostEqual(r.expanded_own_domain.minimum_axis_gap_bound_m, -2)
        self.assertEqual(risk_evidence_from_screen(r.status), RiskEvidence.POTENTIAL)

    def test_covariance_without_residual_never_clear(self):
        target = path("target", start=(0, 300), covariance=((1, 0), (0, 1)), pos_error=None)
        r, = screen(own_path(), target)
        self.assertEqual(r.own_domain.status, ScreenStatus.NO_NOMINAL_CONFLICT)
        self.assertEqual(r.expanded_own_domain.status, ScreenStatus.UNKNOWN)
        self.assertEqual(r.status, ScreenStatus.UNKNOWN)
        self.assertEqual(risk_evidence_from_screen(r.status), RiskEvidence.DOUBT)

    def test_explicit_error_bound_without_covariance(self):
        r, = screen(own_path(), path("t", start=(0, 50), pos_error=2))
        self.assertEqual(r.expanded_own_domain.status, ScreenStatus.NO_NOMINAL_CONFLICT)
        self.assertEqual(risk_evidence_from_screen(r.status), RiskEvidence.NOMINAL_CLEAR_ONLY)

    def test_speed_asymmetry_and_multi_contact(self):
        fast = own_path(speed=(6, 0))
        slow = own_path(speed=(2, 0))
        tf = path("ahead", start=(70, 0), speed=(6, 0))
        ts = path("ahead", start=(70, 0), speed=(2, 0))
        behind = path("behind", start=(-70, 0), speed=(6, 0))
        a, = screen(slow, ts)
        b, c = screen(fast, tf, behind)
        self.assertEqual(a.own_domain.status, ScreenStatus.NO_NOMINAL_CONFLICT)
        self.assertEqual(b.own_domain.status, ScreenStatus.POTENTIAL_CONFLICT)
        self.assertEqual(c.own_domain.status, ScreenStatus.NO_NOMINAL_CONFLICT)

    def test_crossing_between_endpoints_not_missed(self):
        target = path("cross", start=(25, -25), speed=(0, 5), heading=math.pi/2)
        r, = screen(own_path(), target)
        self.assertEqual(r.hull.status, ScreenStatus.POTENTIAL_CONFLICT)
        self.assertEqual(r.hull.first_possible_segment_start_s, 0)
        # Neither endpoint alone is a hull overlap. The centre chords intersect.
        self.assertAlmostEqual(target.states[0].position_m[1], -25)
        self.assertAlmostEqual(target.states[1].position_m[1], 25)

    def test_rotating_hull_midsegment_conservative_and_wrap(self):
        small = HullEnvelope(length_overall_m=2, maximum_beam_m=2,
                             reference_offset_bound_m=0)
        turning = own_path(speed=(0, 0), heading=-math.pi/4, end_heading=math.pi/4)
        t = path("t", start=(19, 0), speed=(0, 0), hull=small)
        r, = screen(turning, t)
        self.assertEqual(r.hull.status, ScreenStatus.POTENTIAL_CONFLICT)
        wrapped = own_path(heading=2*math.pi-0.01, end_heading=0.01)
        s, = screen(wrapped, path("far", start=(0, 100)))
        self.assertEqual(s.hull.circular_fallback_segments, 0)
        self.assertEqual(s.hull.status, ScreenStatus.NO_NOMINAL_CONFLICT)

    def test_heading_jump_fallback(self):
        own = own_path(heading=0, end_heading=math.pi)
        r, = screen(own, path("t", start=(0, 17)))
        self.assertEqual(r.hull.circular_fallback_segments, 1)
        self.assertEqual(r.hull.status, ScreenStatus.POTENTIAL_CONFLICT)

    def test_reference_offset_bound_applied(self):
        t = path("t", start=(0, 8))
        alt = replace(t, hull=replace_hull_offset(t.hull, 2))
        a, = screen(own_path(), t)
        b, = screen(own_path(), alt)
        self.assertEqual(a.hull.status, ScreenStatus.NO_NOMINAL_CONFLICT)
        self.assertEqual(b.hull.status, ScreenStatus.POTENTIAL_CONFLICT)

    def test_missing_profile_mismatch_condition_and_speed_keep_hull_layer(self):
        own, target = own_path(), path("t", start=(0, 300))
        cases = (
            (own, None, "calm", "missing_own_domain_profile"),
            (replace(own, profile_id="bad"), DOMAIN, "calm", "own_profile_or_hull_mismatch"),
            (own, DOMAIN, "shallow", "manoeuvring_scenario_out_of_scope"),
            (own_path(speed=(9, 0)), DOMAIN, "calm", "manoeuvring_scenario_out_of_scope"),
        )
        for own_case, domain, condition, reason in cases:
            with self.subTest(reason=reason):
                r, = screen(own_case, target, domain=domain, condition=condition)
                self.assertEqual(r.hull.status, ScreenStatus.NO_NOMINAL_CONFLICT)
                self.assertEqual(r.own_domain.reason, reason)
                self.assertEqual(r.status, ScreenStatus.UNKNOWN)

    def test_chord_speed_outside_profile_even_if_endpoint_speed_valid(self):
        own = own_path()
        faster = replace(own, states=(own.states[0], replace(own.states[1], position_m=(100, 0))))
        r, = screen(faster, path("t", start=(0, 300)))
        self.assertEqual(r.own_domain.reason, "manoeuvring_scenario_out_of_scope")
        self.assertEqual(r.hull.status, ScreenStatus.NO_NOMINAL_CONFLICT)

    def test_stale_missing_grid_and_malformed_inputs(self):
        t = path("t", start=(0, 300))
        for other in (
            replace(t, observed_at_s=-6),
            replace(t, observed_at_s=1),
            replace(t, hull=None),
            replace(t, source_status="unknown"),
            replace(t, states=t.states[:1]),
            replace(t, states=(replace(t.states[0], time_s=1e-7), t.states[1])),
        ):
            r, = screen(own_path(), other)
            self.assertEqual(r.status, ScreenStatus.UNKNOWN)
        with self.assertRaises(ValueError):
            screen(own_path(), t, t)
        with self.assertRaises(ValueError):
            replace(t.states[0], position_covariance_enu=((1, 4), (4, 1)))
        with self.assertRaises(ValueError):
            replace(t.states[0], heading_error_bound_rad=-1)
        with self.assertRaises(ValueError):
            replace(DOMAIN, manoeuvre=replace(MANOEUVRE, loading_id="other"))

    def test_validated_positive_conflict_not_suppressed_by_missing_uncertainty(self):
        own = own_path()
        mid = replace(own.states[0], time_s=5, position_m=(25, 0))
        own = replace(own, states=(own.states[0], mid, own.states[1]))
        t = path("t", start=(0, 17), pos_error=10)
        tmid = replace(t.states[0], time_s=5, position_m=(25, 17))
        t = replace(t, states=(
            t.states[0], tmid, replace(t.states[1], position_error_bound_m=None),
        ))
        r, = screen(own, t)
        self.assertEqual(r.expanded_own_domain.status, ScreenStatus.POTENTIAL_CONFLICT)
        self.assertIsNone(r.expanded_own_domain.minimum_axis_gap_bound_m)

    def test_rotation_translation_invariance(self):
        phi = 0.73

        def rotated(path_):
            def rot(pair):
                x, y = pair
                return (x*math.cos(phi)-y*math.sin(phi), x*math.sin(phi)+y*math.cos(phi))
            points = []
            for p in path_.states:
                x, y = rot(p.position_m)
                points.append(replace(p, position_m=(x+500, y-70),
                                      ground_velocity_mps=rot(p.ground_velocity_mps),
                                      heading_rad=p.heading_rad+phi))
            return replace(path_, states=tuple(points))

        own = own_path()
        t = path("t", start=(0, 17))
        a, = screen(own, t)
        b, = screen(rotated(own), rotated(t))
        self.assertEqual(a.status, b.status)
        self.assertAlmostEqual(a.expanded_own_domain.minimum_axis_gap_bound_m,
                               b.expanded_own_domain.minimum_axis_gap_bound_m)

    def test_adapter_actual_p51_predictions_and_no_heading_guess(self):
        tracker = TargetTracker(TrackingConfig(5, 30, 5, 0.1, 0.2, 0.05))
        covariance = tuple(tuple(float(i == j) for j in range(4)) for i in range(4))
        tracker.ingest(Observation("t", 0, (0, 50), (5, 0), TARGET_HULL, covariance),
                       received_at_s=0)
        prediction = tracker.predict("t", now_s=0, offsets_s=(0, 10), model=MotionModel.CV)
        missing = VesselPath.from_prediction(prediction)
        self.assertIsNone(missing.states[0].heading_rad)
        self.assertIsNone(missing.states[0].position_error_bound_m)
        self.assertEqual(missing.states[0].position_covariance_enu, ((1, 0), (0, 1)))
        supplied = VesselPath.from_prediction(prediction, headings_rad=(0, 0),
                                             heading_error_bounds_rad=(0, 0),
                                             position_error_bounds_m=(1, 1))
        r, = screen(own_path(), supplied)
        self.assertEqual(r.target_covariance_scope, prediction.covariance_scope)
        self.assertEqual(r.hull.status, ScreenStatus.NO_NOMINAL_CONFLICT)
        with self.assertRaises(ValueError):
            VesselPath.from_prediction(prediction, headings_rad=(0,))

    def test_dense_sample_oracle_no_false_clear_for_chord_hull_intersections(self):
        rng = random.Random(5300)
        known_intrusions = 0
        for _ in range(120):
            start = (rng.uniform(-45, 45), rng.uniform(-45, 45))
            velocity = (rng.uniform(-8, 8), rng.uniform(-8, 8))
            h0, h1 = rng.uniform(-math.pi, math.pi), rng.uniform(-math.pi, math.pi)
            own = own_path(speed=(0, 0), heading=h0, end_heading=h1)
            target = path("t", start=start, speed=velocity, heading=rng.uniform(-math.pi, math.pi))
            result, = screen(own, target)
            delta = math.atan2(math.sin(h1-h0), math.cos(h1-h0))
            for step in range(21):
                time = step/2
                a = rectangle_vertices(0, 0, h0+delta*time/10, DOMAIN.hull)
                b = rectangle_vertices(start[0]+velocity[0]*time, start[1]+velocity[1]*time,
                                       target.states[0].heading_rad, TARGET_HULL)
                if polygon_overlap(a, b):
                    known_intrusions += 1
                    self.assertEqual(result.hull.status, ScreenStatus.POTENTIAL_CONFLICT)
                    break
        self.assertGreater(known_intrusions, 20)


def replace_hull_offset(hull, offset):
    return HullEnvelope(length_overall_m=hull.length_overall_m,
                        maximum_beam_m=hull.maximum_beam_m, reference_offset_bound_m=offset)


def rectangle_vertices(x, y, heading, hull):
    """Independent vertex-based reference SAT for one deterministic sample."""
    a, b = hull.length_overall_m/2, hull.maximum_beam_m/2
    c, s = math.cos(heading), math.sin(heading)
    return [(x+c*u-s*v, y+s*u+c*v) for u, v in ((a, b), (-a, b), (-a, -b), (a, -b))]


def polygon_overlap(a, b):
    for poly in (a, b):
        for i in range(4):
            j = (i+1)%4
            dx, dy = poly[j][0]-poly[i][0], poly[j][1]-poly[i][1]
            pa = [-dy*x+dx*y for x, y in a]
            pb = [-dy*x+dx*y for x, y in b]
            if max(pa) < min(pb) or max(pb) < min(pa):
                return False
    return True


class CargoDomainBindingTests(unittest.TestCase):
    def test_conditional_cargo_loading_metadata_and_explicit_geometry(self):
        root = Path(__file__).resolve().parents[1]
        args = dict(
            design_basis=root/"data/reference_vessels/target_cargo_1000t_design_basis"/
            "design_envelope.yaml",
            dataset_path=root/"data/empirical_priors/yoshimura_2025_s1_s20_public_subset.csv",
            propeller_coefficient_path=root/"data/empirical_priors/wageningen_b_series_re2e6.csv",
            random_seed=20261210, sample_count=1, sample_index=0,
        )
        a = prepare_cargo_profile(**args, profile_id="salt", water_domain="seawater").profile
        b = prepare_cargo_profile(**args, profile_id="fresh", water_domain="freshwater",
                                  h_over_t=1.2).profile
        domains = []
        for profile, condition, decel in ((a, "salt_demo", 0.5), (b, "fresh_demo", 0.3)):
            hydro = profile.loading
            geom = VesselGeometry(
                vessel_id=profile.vessel_id, loading_id=condition, source_reference="synthetic LOA",
                basis="synthetic_test", length_between_perpendiculars_m=hydro.lpp_m,
                length_overall_m=51.5, maximum_beam_m=9,
                hydrostatic_beam_m=hydro.hydrostatic_beam_m,
                draft_m=hydro.draft_m, displacement_mass_kg=hydro.displacement_mass_kg,
                water_density_kg_m3=hydro.water_density_kg_m3,
            )
            m = ManoeuvringScenario(profile.profile_id, condition, condition, "synthetic only",
                                    "synthetic_test", 6, decel, 50)
            with self.assertRaises(ValueError):
                DynamicDomainProfile.from_vessel_profile(
                    profile, reference_offset_bound_m=0, manoeuvre=m, policy=POLICY)
            domain = DynamicDomainProfile.from_vessel_profile(
                replace(profile, navigation_geometry=geom), reference_offset_bound_m=0,
                manoeuvre=m, policy=POLICY)
            domains.append(domain)
            # Actual conditional MMG steps in a zero-current synthetic case.
            model = create_dynamics_model(profile)
            state = ShipState(x_m=0, y_m=0, heading_rad=0,
                              surge_mps=profile.nominal_speed_mps)
            poses = []
            for step in range(11):
                if step in (0, 10):
                    c, s = math.cos(state.heading_rad), math.sin(state.heading_rad)
                    ground = (c*state.surge_mps-s*state.sway_mps,
                              s*state.surge_mps+c*state.sway_mps)
                    poses.append(DomainState.from_ship_state(
                        state, time_s=step, ground_velocity_mps=ground,
                        position_error_bound_m=0, heading_error_bound_rad=0,
                    ))
                if step < 10:
                    state = model.step(state, 0.0, profile.nominal_shaft_rate_rps, 1.0)
            own = VesselPath("own", 0, domain.hull, tuple(poses), profile.profile_id)
            result, = screen(own, path("distant", start=(0, 400)), domain=domain,
                             condition=condition)
            self.assertEqual(result.status, ScreenStatus.NO_NOMINAL_CONFLICT)
            self.assertGreater(poses[-1].position_m[0], 0)
        self.assertAlmostEqual(domains[0].geometry.draft_m, 3)
        self.assertAlmostEqual(domains[1].geometry.draft_m, 3.075)
        self.assertGreater(domains[1].extents(4.5, condition_id="fresh_demo").fore_m,
                           domains[0].extents(4.5, condition_id="salt_demo").fore_m)
        with self.assertRaises(ValueError):
            replace(domains[1], manoeuvre=domains[0].manoeuvre)


if __name__ == "__main__":
    unittest.main()
