"""Explicit profile registry; no implicit vessel fallback or parameter transfer."""

from shipnav.ship_model.nelton_m1102_reference import M1102Parameters
from shipnav.ship_model.vessel_profile import (
    HydrostaticCondition,
    M1102Spec,
    PymaneuveringPresetSpec,
    VesselProfile,
)


class VesselRegistry:
    def __init__(self) -> None:
        self._profiles: dict[str, VesselProfile] = {}

    def register(self, profile: VesselProfile) -> None:
        if profile.profile_id in self._profiles:
            raise ValueError(f"duplicate vessel profile: {profile.profile_id}")
        self._profiles[profile.profile_id] = profile

    def get(self, profile_id: str) -> VesselProfile:
        try:
            return self._profiles[profile_id]
        except KeyError as exc:
            raise KeyError(f"unknown vessel profile: {profile_id}") from exc

    def profile_ids(self) -> tuple[str, ...]:
        return tuple(sorted(self._profiles))


def benchmark_registry() -> VesselRegistry:
    """Fresh registry with existing independently labelled benchmark backends.

    KVLCC2 requires the pinned optional upstream. The M1102 implementation
    uses the source-consistent branch already audited against Table 36.
    No complete LOA/position-reference envelope is inferred from Lpp.
    """
    registry = VesselRegistry()
    registry.register(VesselProfile(
        profile_id="kvlcc2_l64", vessel_id="KVLCC2_L64",
        scale_basis="model_scale", evidence_status="literature_benchmark",
        source_references=("pymaneuvering v2.0.1 VTYPE.KVLCC2_L64 (1:5 scale)",),
        limitations=("optional upstream backend", "not target cargo parameters",
                     "no complete navigation hull envelope registered"),
        backend=PymaneuveringPresetSpec("KVLCC2_L64"),
    ))
    p = M1102Parameters()
    density = 1025.0
    registry.register(VesselProfile(
        profile_id="m1102_table36", vessel_id="M1102",
        scale_basis="model_scale", evidence_status="literature_benchmark",
        source_references=(
            "data/reference_vessels/nelton_m1102_phd_2024/parameter_audit.yaml",
            "docs/nelton_m1102_phd_thesis_audit.md",
        ),
        limitations=(
            "Table 36 numerical reproduction, not full-scale identification",
            "density is a dimensional force scale assumption that cancels in motion",
            "11.6 deg/s Table 36 reproduction interpretation, not measured actuator limit",
            "calm water only; complete navigation envelope unavailable",
        ),
        backend=M1102Spec(p, density, "physical_drag", "figure13_consistent"),
        loading=HydrostaticCondition(
            p.lpp_m, p.breadth_m, p.draft_m, density * p.displacement_volume_m3, density
        ),
        nominal_speed_mps=p.initial_speed_mps, nominal_shaft_rate_rps=p.propeller_rate_rps,
        rudder_max_deg=p.rudder_max_deg, rudder_rate_deg_s=11.6,
    ))
    return registry
