from pathlib import Path

import pytest

from shipnav.ship_model.mmg_shallow_water import (
    VALIDATED_H_OVER_T_RANGE,
    build_mmg_shallow_water_resistance_curve,
    build_shallow_water_resistance_envelope,
    estimate_shallow_water_resistance,
    millward_additional_form_factor,
)
from shipnav.ship_model.target_holtrop_scenarios import (
    DEFAULT_DESIGN_BASIS,
    build_target_scenarios,
    load_target_geometry,
)

DESIGN_BASIS = Path(DEFAULT_DESIGN_BASIS)
SPEEDS = (2.0, 3.0, 4.5, 5.0)


def _parameters():
    geometry = load_target_geometry(DESIGN_BASIS)
    return build_target_scenarios(geometry)[53]


def test_millward_additional_form_factor_matches_published_equation():
    assert millward_additional_form_factor(1.5) == pytest.approx(
        0.644 * 1.5**-1.72
    )
    assert millward_additional_form_factor(19.3) == pytest.approx(
        0.644 * 19.3**-1.72
    )


def test_shallow_water_resistance_increases_as_h_over_t_decreases():
    parameters = _parameters()
    deep = estimate_shallow_water_resistance(4.5, parameters, 19.3)
    medium = estimate_shallow_water_resistance(4.5, parameters, 1.5)
    shallow = estimate_shallow_water_resistance(4.5, parameters, 1.2)

    assert deep.additional_shallow_resistance_n > 0.0
    assert medium.additional_shallow_resistance_n > deep.additional_shallow_resistance_n
    assert shallow.additional_shallow_resistance_n > medium.additional_shallow_resistance_n
    assert shallow.shallow_water_resistance_n > medium.shallow_water_resistance_n
    assert medium.shallow_water_resistance_n > deep.shallow_water_resistance_n
    assert shallow.shallow_water_effective_power_w > deep.shallow_water_effective_power_w
    assert shallow.r0_prime_shallow_water > deep.r0_prime_shallow_water


def test_shallow_water_correction_is_zero_only_when_frictional_resistance_is_zero():
    point = estimate_shallow_water_resistance(4.5, _parameters(), 1.5)

    assert point.frictional_resistance_n > 0.0
    assert point.additional_shallow_resistance_n == pytest.approx(
        point.frictional_resistance_n * point.millward_dk
    )
    assert point.shallow_water_resistance_n == pytest.approx(
        point.deep_water_resistance_n + point.additional_shallow_resistance_n
    )
    assert point.resistance_increase_percent > 0.0


def test_shallow_water_resistance_curve_is_valid_mmg_r0_prime():
    curve = build_mmg_shallow_water_resistance_curve(
        SPEEDS,
        _parameters(),
        h_over_t=1.5,
    )

    curve.validate()

    assert curve.speed_mps == SPEEDS
    assert len(curve.r0_prime) == len(SPEEDS)
    assert all(value > 0.0 for value in curve.r0_prime)


def test_shallow_water_envelope_keeps_each_depth_as_a_separate_scenario():
    report = build_shallow_water_resistance_envelope(
        SPEEDS,
        _parameters(),
        h_over_t_values=(19.3, 3.0, 1.5, 1.2),
    )

    assert report["status"] == "published_shallow_water_resistance_only_sensitivity"
    assert report["validated_h_over_t_range"] == list(VALIDATED_H_OVER_T_RANGE)
    assert [item["h_over_t"] for item in report["scenarios"]] == [
        19.3,
        3.0,
        1.5,
        1.2,
    ]
    assert report["scenarios"][-1]["water_depth_m"] == pytest.approx(3.6)
    assert "Squat, trim" in " ".join(report["limitations"])


@pytest.mark.parametrize(
    ("ratio", "message"),
    [
        (1.19, "published validation range"),
        (20.0, "published validation range"),
        (0.0, "must be finite and positive"),
        (-1.0, "must be finite and positive"),
    ],
)
def test_millward_correction_rejects_out_of_domain_depth_ratio(ratio, message):
    with pytest.raises(ValueError, match=message):
        millward_additional_form_factor(ratio)
