"""Explicit loading, hardware, force balance and planner integration checks."""

from math import radians
from unittest import TestCase

import scripts.run_p510_cargo as cargo
from scripts.run_p54_trajectory_benchmark import evaluate, profile_fixture
from shipnav.local_planner.trajectory_planner import PlanStatus
from shipnav.ship_model.cargo_design import CargoDesign


class CargoDesignTests(TestCase):
    @classmethod
    def setUpClass(cls):
        cls.cases = dict(cargo.scenarios())
        cls.models = {k: cargo.prepare(k, v) for k, v in cls.cases.items()}

    def test_mass_and_water_changes_hold_hardware(self):
        base = self.models["reference"].profile
        for name, draft in (("light", 2.7), ("fresh", 3.075)):
            p = self.models[name].profile
            self.assertAlmostEqual(p.loading.draft_m, draft)
            self.assertAlmostEqual(p.loading.implied_cb, base.loading.implied_cb)
            self.assertEqual(p.backend.propeller.station, base.backend.propeller.station)
            self.assertEqual(p.backend.rudder.geometry, base.backend.rudder.geometry)
            self.assertNotEqual(p.nominal_shaft_rate_rps, base.nominal_shaft_rate_rps)
            self.assertNotEqual(p.backend.resistance_curve, base.backend.resistance_curve)
        light = self.models["light"].profile
        self.assertEqual(light.backend.mass_properties.mass_kg, 900000)
        self.assertNotEqual(light.backend.mass_properties.inertia_zg_kgm2,
                            base.backend.mass_properties.inertia_zg_kgm2)

    def test_geometry_reaches_planner_and_backend(self):
        for name in ("small", "large"):
            p = self.models[name].profile
            design = self.cases[name]
            args = profile_fixture(p, 20)
            self.assertEqual(args["domain"].geometry, design.geometry)
            self.assertEqual(args["water"].loading_id, design.geometry.loading_id)
            self.assertEqual(p.backend.lpp_m, design.geometry.length_between_perpendiculars_m)
            self.assertEqual(p.backend.propeller.station.diameter_m, design.hardware.diameter_m)
            self.assertEqual(evaluate(args).status, PlanStatus.RANKED)

    def test_speed_is_exact_resistance_knot(self):
        p = self.models["speed"].profile
        self.assertEqual(p.nominal_speed_mps, 4.25)
        self.assertIn(4.25, p.backend.resistance_curve.speed_mps)
        for name, model in self.models.items():
            report = model.operating_report
            force = report["nominal_straight_ahead_force_balance"]["total_force_x_n"]
            self.assertLess(abs(force), 0.01)
            self.assertEqual(report["profile_preparation"]["explicit_design"],
                             self.cases[name].model_dump())

    def test_fixed_rpm_shallow_branch_uses_custom_speed(self):
        case = self.cases["speed"]
        p = cargo.prepare("fixed", case, h_over_t=1.5, operating_mode="fixed_deep_water_rpm")
        self.assertAlmostEqual(p.profile.nominal_shaft_rate_rps,
                               self.models["speed"].profile.nominal_shaft_rate_rps)
        self.assertLess(p.profile.nominal_speed_mps, case.speed_mps)

    def test_explicit_gear_and_rudder_limits(self):
        data = self.cases["reference"].model_dump()
        data["hardware"].update(blade_count=5, pitch_diameter_ratio=1.0,
                                rudder_max_deg=27, rudder_rate_deg_s=1.8)
        p = cargo.prepare("changed", CargoDesign(**data)).profile
        limits = profile_fixture(p, 20)["limits"]
        self.assertEqual(limits.rudder_max_rad, radians(27))
        self.assertEqual(limits.rudder_rate_radps, radians(1.8))
        self.assertNotEqual(p.nominal_shaft_rate_rps,
                            self.models["reference"].profile.nominal_shaft_rate_rps)

    def test_bad_dimensions_and_hardware_fail(self):
        for field, changes in (
            ("geometry", {"length_overall_m": 30}),
            ("geometry", {"displacement_mass_kg": 9000000}),
            ("hardware", {"diameter_m": 3}),
            ("hardware", {"blade_count": 9}),
            ("hardware", {"pitch_diameter_ratio": 2}),
            ("hardware", {"rudder_height_m": float("nan")}),
        ):
            data = self.cases["reference"].model_dump()
            data[field].update(changes)
            with self.assertRaises(ValueError):
                CargoDesign(**data)

    def test_reject_extrapolation_and_conflicting_geometry(self):
        base = self.cases["reference"]
        with self.assertRaises(ValueError):
            cargo.prepare("conflict", base, navigation_geometry=base.geometry)
        with self.assertRaises(ValueError):
            cargo.prepare("fast", CargoDesign(**(base.model_dump() | {"speed_mps": 8})))
        with self.assertRaises(ValueError):
            cargo.prepare("outside", base.at_constant_cb(
                loading_id="extreme", displacement_mass_kg=100000, water_density_kg_m3=1025,
            ))
        with self.assertRaises(ValueError):
            base.at_constant_cb(loading_id="reference", displacement_mass_kg=950000,
                                water_density_kg_m3=1025)
