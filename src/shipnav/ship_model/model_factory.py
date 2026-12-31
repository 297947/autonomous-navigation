"""Instantiate fresh project-interface dynamics backends from registered profiles."""

from shipnav.ship_model.interface import ShipDynamicsModel
from shipnav.ship_model.mmg_single_screw import MMGSingleScrewSingleRudderModel
from shipnav.ship_model.nelton_m1102_reference import NeltonM1102ReferenceModel
from shipnav.ship_model.pymaneuvering_adapter import PymaneuveringAdapter
from shipnav.ship_model.vessel_profile import (
    M1102Spec,
    PymaneuveringPresetSpec,
    SingleScrewSpec,
    VesselProfile,
)
from shipnav.ship_model.vessel_registry import VesselRegistry


def create_dynamics_model(profile: VesselProfile) -> ShipDynamicsModel:
    b = profile.backend
    if isinstance(b, SingleScrewSpec):
        return MMGSingleScrewSingleRudderModel(
            b.lpp_m, b.draft_m, b.water_density_kg_m3, b.mass_properties,
            b.hull_derivatives, b.resistance_curve, b.propeller, b.rudder, b.lateral_basis,
        )
    if isinstance(b, M1102Spec):
        return NeltonM1102ReferenceModel(
            resistance_sign_mode=b.resistance_sign_mode,
            drift_angle_sign_mode=b.drift_angle_sign_mode,
            density_kg_m3=b.density_kg_m3, parameters=b.parameters,
        )
    if isinstance(b, PymaneuveringPresetSpec):
        return PymaneuveringAdapter.from_preset(b.preset_name)
    raise ValueError("unsupported vessel backend")


class VesselModelFactory:
    def __init__(self, registry: VesselRegistry) -> None:
        self.registry = registry

    def create(self, profile_id: str) -> ShipDynamicsModel:
        return create_dynamics_model(self.registry.get(profile_id))
