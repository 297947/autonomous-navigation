import importlib.util
import math
import unittest
from dataclasses import replace
from pathlib import Path
from unittest.mock import patch

from shipnav.schemas.navigation import ShipState
from shipnav.ship_model.cargo_profiles import prepare_cargo_profile
from shipnav.ship_model.model_factory import VesselModelFactory
from shipnav.ship_model.vessel_profile import HydrostaticCondition
from shipnav.ship_model.vessel_registry import benchmark_registry

ROOT = Path(__file__).resolve().parents[1]
INPUTS = dict(
    design_basis=ROOT / "data/reference_vessels/target_cargo_1000t_design_basis/design_envelope.yaml",
    dataset_path=ROOT / "data/empirical_priors/yoshimura_2025_s1_s20_public_subset.csv",
    propeller_coefficient_path=ROOT / "data/empirical_priors/wageningen_b_series_re2e6.csv",
    random_seed=20261210, sample_count=1, sample_index=0,
)


def initial(profile):
    return ShipState(x_m=0, y_m=0, heading_rad=0, surge_mps=profile.nominal_speed_mps)


class VesselProfileTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.cargo = prepare_cargo_profile(
            **INPUTS, profile_id="cargo_seawater", water_domain="seawater"
        )
        cls.shallow = prepare_cargo_profile(
            **INPUTS, profile_id="cargo_freshwater_shallow", water_domain="freshwater",
            h_over_t=1.2, operating_mode="fixed_deep_water_rpm",
        )

    def test_registry_no_implicit_selection_and_duplicate(self):
        registry = benchmark_registry()
        self.assertEqual(registry.profile_ids(), ("kvlcc2_l64", "m1102_table36"))
        with self.assertRaises(KeyError):
            VesselModelFactory(registry).create("unknown")
        with self.assertRaises(ValueError):
            registry.register(registry.get("m1102_table36"))

    def test_kvlcc_adapter_dispatched_to_explicit_preset(self):
        registry = benchmark_registry()
        with patch("shipnav.ship_model.model_factory.PymaneuveringAdapter.from_preset") as build:
            result = VesselModelFactory(registry).create("kvlcc2_l64")
            build.assert_called_once_with("KVLCC2_L64")
            self.assertIs(result, build.return_value)

    @unittest.skipUnless(importlib.util.find_spec("pymaneuvering"), "optional backend not installed")
    def test_kvlcc_real_optional_preset_can_step(self):
        registry = benchmark_registry()
        model = VesselModelFactory(registry).create("kvlcc2_l64")
        s = ShipState(x_m=0, y_m=0, heading_rad=0, surge_mps=3.85)
        # Explicit synthetic short integration probe, not a manoeuvring acceptance test.
        rate = float(model.backend.nps_from_u(s.surge_mps))
        self.assertTrue(math.isfinite(rate) and rate > 0)
        updated = model.step(s, 0.0, rate, 0.05)
        self.assertTrue(all(math.isfinite(v) for v in updated.model_dump().values()))

    def test_m1102_and_cargo_share_step_interface_and_remain_distinct(self):
        registry = benchmark_registry()
        registry.register(self.cargo.profile)
        factory = VesselModelFactory(registry)
        results = {}
        for profile_id in ("m1102_table36", "cargo_seawater"):
            profile = registry.get(profile_id)
            model = factory.create(profile_id)
            self.assertIsNot(model, factory.create(profile_id))
            s = initial(profile)
            updated = model.step(s, math.radians(3), profile.nominal_shaft_rate_rps, 0.01)
            self.assertTrue(all(math.isfinite(v) for v in updated.model_dump().values()))
            self.assertGreater(updated.x_m, 0)
            self.assertIsNone(profile.navigation_geometry)
            results[profile_id] = updated
        self.assertGreater(results["cargo_seawater"].x_m, results["m1102_table36"].x_m)
        self.assertEqual(registry.get("m1102_table36").scale_basis, "model_scale")
        self.assertEqual(registry.get("cargo_seawater").evidence_status, "empirical_scenario")

    def test_loading_changes_regenerate_cargo_parameters(self):
        a, b = self.cargo.profile, self.shallow.profile
        self.assertAlmostEqual(a.loading.displacement_mass_kg, b.loading.displacement_mass_kg)
        self.assertAlmostEqual(a.loading.draft_m, 3.0)
        self.assertAlmostEqual(b.loading.draft_m, 3.075)
        self.assertAlmostEqual(b.loading.water_density_kg_m3, 1000)
        self.assertEqual(b.resistance_h_over_t, 1.2)
        self.assertLess(b.nominal_speed_mps, a.nominal_speed_mps)
        self.assertEqual(b.backend.propeller.station.diameter_m,
                         a.backend.propeller.station.diameter_m)
        self.assertNotEqual(a.backend.resistance_curve, b.backend.resistance_curve)
        registry = benchmark_registry()
        registry.register(b)
        result = VesselModelFactory(registry).create(b.profile_id).step(
            initial(b), 0, b.nominal_shaft_rate_rps, 0.01
        )
        self.assertAlmostEqual(result.surge_mps, b.nominal_speed_mps, places=6)
        self.assertIsNotNone(self.shallow.operating_report["propeller"]["fixed_rpm_equilibrium"])

    def test_reject_geometry_only_change_without_new_backend(self):
        p = self.cargo.profile
        with self.assertRaisesRegex(ValueError, "does not match"):
            replace(p, loading=replace(p.loading, draft_m=3.1))
        with self.assertRaises(ValueError):
            HydrostaticCondition(48.41, 9, 1, 1_000_000, 1025)

    def test_deterministic_profile_preparation(self):
        again = prepare_cargo_profile(
            **INPUTS, profile_id="cargo_seawater", water_domain="seawater"
        )
        self.assertEqual(again.profile, self.cargo.profile)
        self.assertEqual(again.operating_report, self.cargo.operating_report)

    def test_invalid_sample_or_depth_fails(self):
        with self.assertRaises(ValueError):
            prepare_cargo_profile(
                **{**INPUTS, "sample_index": 1}, profile_id="bad", water_domain="seawater"
            )
        with self.assertRaises(ValueError):
            prepare_cargo_profile(
                **INPUTS, profile_id="bad", water_domain="seawater", h_over_t=1.0
            )


if __name__ == "__main__":
    unittest.main()
