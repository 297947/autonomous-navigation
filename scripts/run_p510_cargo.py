"""Build explicit cargo scenarios and compare zero-rudder balance and turning response."""

import argparse
import json
from dataclasses import asdict
from math import degrees, radians
from pathlib import Path

from shipnav.schemas.navigation import ShipState
from shipnav.ship_model.cargo_design import CargoDesign
from shipnav.ship_model.cargo_profiles import prepare_cargo_profile
from shipnav.ship_model.model_factory import create_dynamics_model

ROOT = Path(__file__).resolve().parents[1]
DATA = ROOT / "data/empirical_priors"
REFERENCE = ROOT / "data/experiments/p510_cargo.json"


def scenarios():
    base = CargoDesign.model_validate_json(REFERENCE.read_text())
    yield "reference", base
    for name, mass, density in (("light", 900000, 1025), ("fresh", 1000000, 1000)):
        yield name, base.at_constant_cb(
            loading_id=name, displacement_mass_kg=mass, water_density_kg_m3=density,
        )
    for name, mass, lpp, beam, draft, diameter, area, height in (
        ("small", 800000, 45, 8.5, 2.75, 1.85, 3.5, 2.3),
        ("large", 1250000, 53, 9.6, 3.2, 2.15, 4.6, 2.6),
    ):
        data = base.model_dump()
        data["geometry"].update(
            vessel_id=name, length_between_perpendiculars_m=lpp, length_overall_m=lpp+3.5,
            hydrostatic_beam_m=beam, maximum_beam_m=beam, draft_m=draft,
            displacement_mass_kg=mass, source_reference=f"P5.10 synthetic {name} hull",
        )
        data["hardware"].update(diameter_m=diameter, rudder_area_m2=area,
                                rudder_height_m=height)
        yield name, CargoDesign(**data)
    yield "speed", CargoDesign(**(base.model_dump() | {"speed_mps": 4.25}))


def prepare(name, design, **options):
    density = design.geometry.water_density_kg_m3
    return prepare_cargo_profile(
        profile_id=name, design_basis=design,
        dataset_path=DATA/"yoshimura_2025_s1_s20_public_subset.csv",
        propeller_coefficient_path=DATA/"wageningen_b_series_re2e6.csv",
        random_seed=20261210, sample_count=1, sample_index=0,
        water_domain="freshwater" if density == 1000 else "seawater", **options,
    )


def response(name, design):
    prepared = prepare(name, design)
    p = prepared.profile
    report = prepared.operating_report
    model = create_dynamics_model(p)
    initial = ShipState(x_m=0, y_m=0, heading_rad=0, surge_mps=p.nominal_speed_mps)
    straight = turning = initial
    dt = 0.25
    for i in range(1, 241):
        angle = min(15, p.rudder_max_deg, i*dt*p.rudder_rate_deg_s)
        straight = model.step(straight, 0, p.nominal_shaft_rate_rps, dt)
        turning = model.step(turning, radians(angle), p.nominal_shaft_rate_rps, dt)
    balance = report["nominal_straight_ahead_force_balance"]
    return {
        "design": design.model_dump(), "cb": p.loading.implied_cb,
        "prior_case": report["source_case_id"],
        "mass_properties": asdict(p.backend.mass_properties),
        "resistance_n": report["operating_resistance_n"],
        "shaft_rpm": 60*p.nominal_shaft_rate_rps,
        "shaft_power_kw": report["propeller"]["nominal_shaft_power_w"]/1000,
        "surge_residual_n": balance["total_force_x_n"],
        "straight_speed_error_mps": straight.surge_mps-p.nominal_speed_mps,
        "turn_60s": turning.model_dump(), "heading_deg_mod_360": degrees(turning.heading_rad)%360,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--design", type=Path, help="One explicit CargoDesign JSON file")
    parser.add_argument("--json-out", type=Path)
    args = parser.parse_args()
    cases = scenarios() if args.design is None else [
        ("custom", CargoDesign.model_validate_json(args.design.read_text()))
    ]
    result = {}
    for name, design in cases:
        r = response(name, design)
        result[name] = r
        print(name, r["shaft_rpm"], r["shaft_power_kw"], r["heading_deg_mod_360"],
              r["surge_residual_n"], r["straight_speed_error_mps"])
    output = json.dumps(result, allow_nan=False, indent=2)
    if args.json_out:
        args.json_out.parent.mkdir(parents=True, exist_ok=True)
        args.json_out.write_text(output+"\n")
    return 0 if all(abs(r["surge_residual_n"]) < 0.01
                    and abs(r["straight_speed_error_mps"]) < 1e-5
                    for r in result.values()) else 1


if __name__ == "__main__":
    raise SystemExit(main())
