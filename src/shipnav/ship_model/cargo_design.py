"""Explicit scenario inputs for rebuilding a single-screw cargo MMG profile."""

from math import isfinite

from pydantic import BaseModel, ConfigDict, Field, model_validator

from shipnav.schemas.vessel import VesselGeometry
from shipnav.ship_model.wageningen_b_series import WageningenBSeriesGeometry


class CargoHardware(BaseModel):
    model_config = ConfigDict(extra="forbid", frozen=True, allow_inf_nan=False, strict=True)

    source_reference: str = Field(min_length=1)
    diameter_m: float = Field(gt=0)
    blade_count: int
    pitch_diameter_ratio: float
    expanded_area_ratio: float
    rudder_area_m2: float = Field(gt=0)
    rudder_height_m: float = Field(gt=0)
    rudder_max_deg: float = Field(gt=0, lt=90)
    rudder_rate_deg_s: float = Field(gt=0)

    @model_validator(mode="after")
    def validate_hardware(self):
        self.propeller.validate()
        if not self.source_reference.strip() or self.diameter_m > self.rudder_height_m:
            raise ValueError("provide a hardware source and MMG eta Dp/H <= 1")
        return self

    @property
    def propeller(self) -> WageningenBSeriesGeometry:
        return WageningenBSeriesGeometry(
            blade_count=self.blade_count, pitch_diameter_ratio=self.pitch_diameter_ratio,
            expanded_area_ratio=self.expanded_area_ratio,
        )


class CargoDesign(BaseModel):
    """One explicit reference loading and fixed hardware for a scenario family."""

    model_config = ConfigDict(extra="forbid", frozen=True, allow_inf_nan=False, strict=True)

    geometry: VesselGeometry
    hardware: CargoHardware
    speed_mps: float = Field(gt=0)

    @model_validator(mode="after")
    def check_identity(self):
        g = self.geometry
        if not all(x.strip() for x in (g.source_reference, g.loading_id, g.vessel_id)):
            raise ValueError("nonempty geometry provenance and identifiers required")
        return self

    def at_constant_cb(self, *, loading_id: str, displacement_mass_kg: float,
                       water_density_kg_m3: float) -> "CargoDesign":
        """Sensitivity approximation only. Supply measured draft directly when available."""
        g = self.geometry
        if not loading_id.strip() or loading_id == g.loading_id:
            raise ValueError("supply a distinct loading ID")
        if not all(isfinite(x) and x > 0 for x in (displacement_mass_kg, water_density_kg_m3)):
            raise ValueError("positive finite displacement mass and density required")
        draft = displacement_mass_kg / (
            water_density_kg_m3 * g.length_between_perpendiculars_m
            * g.hydrostatic_beam_m * g.implied_block_coefficient
        )
        geometry = VesselGeometry(**(g.model_dump() | {
            "draft_m": draft, "displacement_mass_kg": displacement_mass_kg,
            "water_density_kg_m3": water_density_kg_m3, "loading_id": loading_id,
            "basis": "empirical_scenario",
            "source_reference": f"constant-Cb approximation from {g.loading_id}, "
                                f"Cb={g.implied_block_coefficient:.12g}, {g.source_reference}",
        }))
        return CargoDesign(geometry=geometry, hardware=self.hardware, speed_mps=self.speed_mps)
