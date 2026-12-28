"""Immutable, source-labelled vessel profiles for explicit dynamics selection.

Profiles are simulation cases, not operational approvals. Parameter sets cannot
be transferred between hull/loading/propulsion configurations automatically.
"""

from __future__ import annotations

from dataclasses import dataclass
from math import isclose, isfinite
from typing import Literal

from shipnav.schemas.vessel import VesselGeometry
from shipnav.ship_model.mmg_inverse_dynamics import MMGMassProperties
from shipnav.ship_model.mmg_single_screw import (
    LateralBasis,
    MMGBetaHullDerivatives,
    MMGSingleScrewSingleRudderModel,
    ResistanceCoefficientCurve,
    SingleRudderConfiguration,
    SingleScrewPropellerConfiguration,
)
from shipnav.ship_model.nelton_m1102_reference import M1102Parameters


@dataclass(frozen=True)
class HydrostaticCondition:
    """Known/assumed hydrostatic particulars, without inventing LOA or hull bounds."""

    lpp_m: float
    hydrostatic_beam_m: float
    draft_m: float
    displacement_mass_kg: float
    water_density_kg_m3: float

    def __post_init__(self) -> None:
        if not all(isfinite(v) and v > 0 for v in (
            self.lpp_m, self.hydrostatic_beam_m, self.draft_m,
            self.displacement_mass_kg, self.water_density_kg_m3,
        )):
            raise ValueError("hydrostatic inputs must be finite and positive")
        if not 0 < self.implied_cb <= 1:
            raise ValueError("hydrostatic inputs imply an impossible block coefficient")

    @property
    def volume_m3(self) -> float:
        return self.displacement_mass_kg / self.water_density_kg_m3

    @property
    def implied_cb(self) -> float:
        return self.volume_m3 / (self.lpp_m * self.hydrostatic_beam_m * self.draft_m)


@dataclass(frozen=True)
class SingleScrewSpec:
    """One complete single-screw/single-rudder numeric configuration."""

    lpp_m: float
    draft_m: float
    water_density_kg_m3: float
    mass_properties: MMGMassProperties
    hull_derivatives: MMGBetaHullDerivatives
    resistance_curve: ResistanceCoefficientCurve
    propeller: SingleScrewPropellerConfiguration
    rudder: SingleRudderConfiguration
    lateral_basis: LateralBasis

    @classmethod
    def from_model(cls, model: MMGSingleScrewSingleRudderModel) -> SingleScrewSpec:
        return cls(
            model.lpp_m, model.draft_m, model.water_density_kg_m3,
            model.mass_properties, model.hull_derivatives, model.resistance_curve,
            model.propeller, model.rudder, model.lateral_basis,
        )


@dataclass(frozen=True)
class M1102Spec:
    """Published reference parameters and explicit equation interpretation."""

    parameters: M1102Parameters
    density_kg_m3: float
    resistance_sign_mode: Literal["physical_drag", "literal_equation"]
    drift_angle_sign_mode: Literal["printed_eq32", "figure13_consistent"]

    def __post_init__(self) -> None:
        if not isfinite(self.density_kg_m3) or self.density_kg_m3 <= 0:
            raise ValueError("M1102 density must be finite and positive")


@dataclass(frozen=True)
class PymaneuveringPresetSpec:
    """Explicit upstream preset name; optional upstream dependency is lazy."""

    preset_name: str

    def __post_init__(self) -> None:
        if not self.preset_name.strip():
            raise ValueError("preset name is required")


BackendSpec = SingleScrewSpec | M1102Spec | PymaneuveringPresetSpec


@dataclass(frozen=True)
class VesselProfile:
    profile_id: str
    vessel_id: str
    scale_basis: Literal["model_scale", "full_scale", "design_scenario"]
    evidence_status: Literal["literature_benchmark", "empirical_scenario", "synthetic_test"]
    source_references: tuple[str, ...]
    limitations: tuple[str, ...]
    backend: BackendSpec
    loading: HydrostaticCondition | None = None
    navigation_geometry: VesselGeometry | None = None
    nominal_speed_mps: float | None = None
    nominal_shaft_rate_rps: float | None = None
    rudder_max_deg: float | None = None
    rudder_rate_deg_s: float | None = None
    resistance_h_over_t: float | None = None

    def __post_init__(self) -> None:
        if not self.profile_id.strip() or not self.vessel_id.strip():
            raise ValueError("profile and vessel identifiers are required")
        if self.scale_basis not in ("model_scale", "full_scale", "design_scenario"):
            raise ValueError("unsupported scale basis")
        if self.evidence_status not in (
            "literature_benchmark", "empirical_scenario", "synthetic_test",
        ):
            raise ValueError("unsupported evidence status")
        if not isinstance(self.backend, (SingleScrewSpec, M1102Spec, PymaneuveringPresetSpec)):
            raise ValueError("unsupported backend configuration")
        object.__setattr__(self, "source_references", tuple(self.source_references))
        object.__setattr__(self, "limitations", tuple(self.limitations))
        if (not self.source_references or not all(s.strip() for s in self.source_references)
                or not self.limitations or not all(s.strip() for s in self.limitations)):
            raise ValueError("explicit sources and limitations are required")
        for v in (self.nominal_speed_mps, self.nominal_shaft_rate_rps,
                  self.rudder_max_deg, self.rudder_rate_deg_s, self.resistance_h_over_t):
            if v is not None and (not isfinite(v) or v <= 0):
                raise ValueError("provided operating metadata must be finite and positive")
        if self.resistance_h_over_t is not None and not isinstance(self.backend, SingleScrewSpec):
            raise ValueError("precomputed resistance depth ratio needs a single-screw spec")
        if self.navigation_geometry is not None:
            g = self.navigation_geometry
            if g.vessel_id != self.vessel_id or self.loading is None:
                raise ValueError("navigation geometry must match vessel and declared loading")
            self._check_loading((
                g.length_between_perpendiculars_m, g.hydrostatic_beam_m, g.draft_m,
                g.displacement_mass_kg, g.water_density_kg_m3,
            ))
        if isinstance(self.backend, SingleScrewSpec):
            if self.loading is None:
                raise ValueError("single-screw profile requires explicit hydrostatic loading")
            b = self.backend
            self._check_loading((
                b.lpp_m, self.loading.hydrostatic_beam_m, b.draft_m,
                b.mass_properties.mass_kg, b.water_density_kg_m3,
            ))
        if isinstance(self.backend, M1102Spec) and self.loading is not None:
            b = self.backend
            p = b.parameters
            self._check_loading((
                p.lpp_m, p.breadth_m, p.draft_m,
                p.displacement_volume_m3 * b.density_kg_m3, b.density_kg_m3,
            ))

    def _check_loading(self, expected: tuple[float, ...]) -> None:
        assert self.loading is not None
        g = self.loading
        actual = (g.lpp_m, g.hydrostatic_beam_m, g.draft_m,
                  g.displacement_mass_kg, g.water_density_kg_m3)
        if not all(isclose(x, y, rel_tol=1e-9, abs_tol=1e-9)
                   for x, y in zip(actual, expected)):
            raise ValueError("profile loading does not match backend/geometry parameters")
