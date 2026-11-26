import pytest

from scripts.validate_mmg_benchmark import validate_benchmark_summary


def valid_summary():
    turn = {
        "advance_90_m": 100.0,
        "transfer_90_m": 80.0,
        "tactical_diameter_180_m": 150.0,
        "time_to_90_deg_s": 50.0,
        "time_to_180_deg_s": 90.0,
    }
    return {
        "turning": {
            "pymaneuvering": dict(turn),
            "shipmmg": dict(turn),
        },
        "zigzag": {
            "pymaneuvering_switch_events": [{}, {}],
            "shipmmg_switch_events": [{}, {}],
        },
    }


def test_validate_benchmark_summary_accepts_complete_trials():
    assert validate_benchmark_summary(valid_summary()) == []


def test_validate_benchmark_summary_rejects_incomplete_turning():
    summary = valid_summary()
    summary["turning"]["shipmmg"]["tactical_diameter_180_m"] = None
    errors = validate_benchmark_summary(summary)
    assert any("ShipMMG" in error or "shipmmg" in error for error in errors)
    assert any("Tactical Diameter" in error for error in errors)


def test_validate_benchmark_summary_requires_two_switches_per_backend():
    summary = valid_summary()
    summary["zigzag"]["shipmmg_switch_events"] = [{}]
    errors = validate_benchmark_summary(summary)
    assert any("shipmmg_switch_events" in error for error in errors)


def test_validate_benchmark_summary_rejects_missing_sections():
    errors = validate_benchmark_summary({})
    assert any("turning section" in error for error in errors)
    assert any("zigzag section" in error for error in errors)


def test_validate_benchmark_summary_requires_positive_switch_count():
    with pytest.raises(ValueError, match="at least one"):
        validate_benchmark_summary(valid_summary(), min_switch_events=0)
