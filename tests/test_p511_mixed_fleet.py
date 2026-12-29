"""P5.11 profile-specific response and synchronized mixed-fleet contracts."""

from dataclasses import replace
from unittest import TestCase

from scripts.run_p511_mixed_fleet import CONFIG, aggregate, cases, pair, run_case
from shipnav.simulation.closed_loop_colav import SimulationStatus
from shipnav.simulation.reciprocal_colav import run_reciprocal_colav
from shipnav.simulation.turn_response import probe_turn_response


class MixedFleetTests(TestCase):
    def test_each_profile_has_own_response_and_bounds(self):
        a, b = pair(*cases()["mixed"])
        self.assertNotEqual(a.setup.domain.hull, b.setup.domain.hull)
        self.assertNotEqual(a.setup.current.shaft_rps, b.setup.current.shaft_rps)
        values = []
        for spec in (a, b):
            p = spec.setup.profile
            response = probe_turn_response(p)
            self.assertGreater(min(response.port_m, response.starboard_m), 0)
            self.assertEqual(spec.setup.domain.manoeuvre.scenario_turn_radius_m,
                             max(50, response.larger_m))
            self.assertEqual(spec.setup.domain.geometry, p.navigation_geometry)
            self.assertEqual(spec.setup.current.shaft_rps, p.nominal_shaft_rate_rps)
            values.append(response.larger_m)
        self.assertNotEqual(*values)

    def test_loading_does_not_alias_actors(self):
        a, b = pair(*cases()["loading"])
        p, q = a.setup.profile, b.setup.profile
        self.assertEqual(p.vessel_id, q.vessel_id)
        self.assertNotEqual(p.profile_id, q.profile_id)
        self.assertNotEqual(a.setup.own_id, b.setup.own_id)
        self.assertEqual(p.backend.propeller.station, q.backend.propeller.station)
        self.assertEqual(p.backend.rudder.geometry, q.backend.rudder.geometry)
        self.assertNotEqual(p.backend.mass_properties, q.backend.mass_properties)
        self.assertNotEqual(a.setup.domain.geometry.loading_id, b.setup.domain.geometry.loading_id)

    def test_response_requires_operating_metadata(self):
        a, _ = pair(*cases()["mixed"])
        with self.assertRaises(ValueError):
            probe_turn_response(replace(a.setup.profile, nominal_shaft_rate_rps=None))

    def test_conflict_diagnostics_and_completion_denominator(self):
        results = {name: run_case(name) for name in ("crossing", "overtaking")}
        for item in results.values():
            self.assertTrue(item["matches"])
            self.assertEqual(item["status"], SimulationStatus.NO_ELIGIBLE)
            self.assertIsNone(item["minimum_committed_gap_m"])
            self.assertIsNotNone(item["initial_decisions"][0]["chosen"])
            self.assertIsNone(item["initial_decisions"][1]["chosen"])
            self.assertTrue(all(a["pending"] for a in item["agents"]))
        self.assertEqual(aggregate(results)["completion_fraction"], 0)

    def test_short_run_preserves_duties_and_both_clocks(self):
        cfg = replace(CONFIG, max_cycles=1)
        specs = pair(*cases()["mixed"], cfg=cfg)
        result = run_reciprocal_colav(specs, cfg)
        self.assertEqual(result.status, SimulationStatus.BUDGET_COMPLETE)
        a, b = result.agents
        self.assertGreater(result.end_s, 0)
        self.assertEqual([p.time_s for p in a.executed], [p.time_s for p in b.executed])
        self.assertEqual(a.pending_ids, ("B",))
        self.assertEqual(b.pending_ids, ("A",))
