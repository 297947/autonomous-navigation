"""Vessel-specific geometry/loading inputs, independent of dynamics backend."""

from math import hypot
from typing import Literal

from pydantic import BaseModel, ConfigDict, Field, model_validator


class HullEnvelope(BaseModel):
    """Conservative planar rectangle bound about a declared position reference.

    Dimensions must bound the entire hull (LOA, maximum breadth), not Lpp.
    The reference offset is a declared upper bound on the distance from the
    reported position to the rectangle centre (e.g. AIS antenna or model origin).
    """

    model_config = ConfigDict(extra="forbid", frozen=True, allow_inf_nan=False)

    length_overall_m: float = Field(gt=0)
    maximum_beam_m: float = Field(gt=0)
    reference_offset_bound_m: float = Field(ge=0)

    @property
    def bounding_radius_m(self) -> float:
        return hypot(self.length_overall_m / 2, self.maximum_beam_m / 2) + (
            self.reference_offset_bound_m
        )


class VesselGeometry(BaseModel):
    """One immutable, source-labelled hull/loading condition, not a full MMG profile.

    Changing geometry does not identify hull derivatives, propulsion, rudder
    coefficients, inertia or actuator limits. These must be re-established for
    the selected dynamics backend and loading/environment domain.
    """

    model_config = ConfigDict(extra="forbid", frozen=True, allow_inf_nan=False)

    vessel_id: str = Field(min_length=1)
    loading_id: str = Field(min_length=1)
    source_reference: str = Field(min_length=1)
    basis: Literal["documented", "empirical_scenario", "synthetic_test"]
    length_between_perpendiculars_m: float = Field(gt=0)
    length_overall_m: float = Field(gt=0)
    maximum_beam_m: float = Field(gt=0)
    hydrostatic_beam_m: float = Field(gt=0)
    draft_m: float = Field(gt=0)
    displacement_mass_kg: float = Field(gt=0)
    water_density_kg_m3: float = Field(gt=0)

    @property
    def displacement_volume_m3(self) -> float:
        return self.displacement_mass_kg / self.water_density_kg_m3

    @property
    def implied_block_coefficient(self) -> float:
        return self.displacement_volume_m3 / (
            self.length_between_perpendiculars_m * self.hydrostatic_beam_m * self.draft_m
        )

    @model_validator(mode="after")
    def check_geometry(self):
        if self.length_overall_m < self.length_between_perpendiculars_m:
            raise ValueError("length overall must be >= length between perpendiculars")
        if self.hydrostatic_beam_m > self.maximum_beam_m:
            raise ValueError("hydrostatic beam must be <= maximum hull beam")
        if not 0 < self.implied_block_coefficient <= 1:
            raise ValueError("mass/density/dimensions imply an impossible block coefficient")
        return self

    def hull_envelope(self, *, reference_offset_bound_m: float) -> HullEnvelope:
        return HullEnvelope(
            length_overall_m=self.length_overall_m,
            maximum_beam_m=self.maximum_beam_m,
            reference_offset_bound_m=reference_offset_bound_m,
        )
