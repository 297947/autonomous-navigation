import csv
import hashlib
import json

import pytest

from scripts.validate_mmg_trial_data import REQUIRED_COLUMNS, validate_trial_dataset


def _write_dataset(tmp_path, maneuver="turning_circle", rudders=None):
    csv_path = tmp_path / "trial.csv"
    if rudders is None:
        rudders = [0.0, 0.1, 0.2, 0.2]
    rows = []
    for index, rudder in enumerate(rudders):
        rows.append(
            {
                "time_s": index * 0.5,
                "x_east_m": index * 1.2,
                "y_north_m": index * 0.1,
                "heading_enu_rad": index * 0.01,
                "surge_mps": 2.4,
                "sway_mps": 0.02,
                "yaw_rate_radps": 0.01,
                "rudder_angle_rad": rudder,
                "propeller_rps": 3.1,
            }
        )
    with csv_path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=REQUIRED_COLUMNS)
        writer.writeheader()
        writer.writerows(rows)

    channels = {}
    for name, unit in {
        "time_s": "s",
        "x_east_m": "m",
        "y_north_m": "m",
        "heading_enu_rad": "rad",
        "surge_mps": "m/s",
        "sway_mps": "m/s",
        "yaw_rate_radps": "rad/s",
        "rudder_angle_rad": "rad",
        "propeller_rps": "rev/s",
    }.items():
        channels[name] = {
            "unit": unit,
            "method": "measured",
            "source_locator": f"trial recorder channel {name}",
            "uncertainty": "not_reported",
        }

    manifest = {
        "dataset_id": "trial-001",
        "vessel_id": "target-ship-001",
        "loading_condition": "design load",
        "test_condition": "calm water, documented rpm and rudder schedule",
        "raw_source_reference": "evidence/sea_trial_original.csv",
        "source_type": "sea_trial",
        "maneuver": maneuver,
        "scale_basis": "full_scale",
        "scale_to_full": 1.0,
        "coordinate_convention": "enu",
        "normalized_csv_sha256": hashlib.sha256(csv_path.read_bytes()).hexdigest(),
        "channels": channels,
    }
    manifest_path = tmp_path / "manifest.json"
    manifest_path.write_text(json.dumps(manifest), encoding="utf-8")
    return csv_path, manifest_path, manifest


def test_valid_turning_circle_dataset_passes_structural_and_provenance_checks(tmp_path):
    csv_path, manifest_path, _ = _write_dataset(tmp_path)

    report = validate_trial_dataset(csv_path, manifest_path)

    assert report["status"] == "valid_dataset"
    assert report["dataset_valid"] is True
    assert report["sample_count"] == 4
    assert report["duration_s"] == pytest.approx(1.5)
    assert report["median_sample_interval_s"] == pytest.approx(0.5)
    assert report["errors"] == []
    assert "does not identify MMG coefficients" in report["scope_note"]


def test_rejects_csv_hash_mismatch(tmp_path):
    csv_path, manifest_path, manifest = _write_dataset(tmp_path)
    manifest["normalized_csv_sha256"] = "0" * 64
    manifest_path.write_text(json.dumps(manifest), encoding="utf-8")

    report = validate_trial_dataset(csv_path, manifest_path)

    assert report["dataset_valid"] is False
    assert any("SHA-256 does not match" in error for error in report["errors"])


def test_rejects_missing_required_state_channels(tmp_path):
    csv_path, manifest_path, _ = _write_dataset(tmp_path)
    with csv_path.open(newline="", encoding="utf-8") as stream:
        rows = list(csv.DictReader(stream))
    with csv_path.open("w", newline="", encoding="utf-8") as stream:
        fields = [name for name in REQUIRED_COLUMNS if name != "sway_mps"]
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerows(
            [
                {key: value for key, value in row.items() if key in fields}
                for row in rows
            ]
        )

    report = validate_trial_dataset(csv_path, manifest_path)

    assert report["dataset_valid"] is False
    assert any("sway_mps" in error for error in report["errors"])


def test_rejects_non_monotonic_time(tmp_path):
    csv_path, manifest_path, manifest = _write_dataset(tmp_path)
    with csv_path.open(newline="", encoding="utf-8") as stream:
        rows = list(csv.DictReader(stream))
    rows[2]["time_s"] = rows[1]["time_s"]
    with csv_path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=REQUIRED_COLUMNS)
        writer.writeheader()
        writer.writerows(rows)
    manifest["normalized_csv_sha256"] = hashlib.sha256(csv_path.read_bytes()).hexdigest()
    manifest_path.write_text(json.dumps(manifest), encoding="utf-8")

    report = validate_trial_dataset(csv_path, manifest_path)

    assert report["dataset_valid"] is False
    assert any("strictly increasing" in error for error in report["errors"])


def test_rejects_nan_or_infinite_state_values(tmp_path):
    csv_path, manifest_path, manifest = _write_dataset(tmp_path)
    with csv_path.open(newline="", encoding="utf-8") as stream:
        rows = list(csv.DictReader(stream))
    rows[1]["yaw_rate_radps"] = "nan"
    with csv_path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=REQUIRED_COLUMNS)
        writer.writeheader()
        writer.writerows(rows)
    manifest["normalized_csv_sha256"] = hashlib.sha256(csv_path.read_bytes()).hexdigest()
    manifest_path.write_text(json.dumps(manifest), encoding="utf-8")

    report = validate_trial_dataset(csv_path, manifest_path)

    assert report["dataset_valid"] is False
    assert any("yaw_rate_radps must be finite" in error for error in report["errors"])


def test_zigzag_requires_two_nonzero_rudder_reversals(tmp_path):
    csv_path, manifest_path, _ = _write_dataset(
        tmp_path,
        maneuver="zigzag",
        rudders=[0.0, 0.1, 0.1, -0.1],
    )

    report = validate_trial_dataset(csv_path, manifest_path)

    assert report["dataset_valid"] is False
    assert any("at least two non-zero rudder sign reversals" in error for error in report["errors"])


def test_zigzag_with_two_rudder_reversals_passes_input_excitation_gate(tmp_path):
    csv_path, manifest_path, _ = _write_dataset(
        tmp_path,
        maneuver="zigzag",
        rudders=[0.0, 0.1, -0.1, 0.1],
    )

    report = validate_trial_dataset(csv_path, manifest_path)

    assert report["dataset_valid"] is True


def test_rejects_missing_channel_provenance_and_wrong_units(tmp_path):
    csv_path, manifest_path, manifest = _write_dataset(tmp_path)
    del manifest["channels"]["surge_mps"]
    manifest["channels"]["heading_enu_rad"]["unit"] = "deg"
    manifest_path.write_text(json.dumps(manifest), encoding="utf-8")

    report = validate_trial_dataset(csv_path, manifest_path)

    assert report["dataset_valid"] is False
    assert any("channels.surge_mps is missing" in error for error in report["errors"])
    assert any("heading_enu_rad.unit must be 'rad'" in error for error in report["errors"])


def test_rejects_model_scale_without_scale_ratio(tmp_path):
    csv_path, manifest_path, manifest = _write_dataset(tmp_path)
    manifest["scale_basis"] = "model_scale"
    manifest["scale_to_full"] = None
    manifest_path.write_text(json.dumps(manifest), encoding="utf-8")

    report = validate_trial_dataset(csv_path, manifest_path)

    assert report["dataset_valid"] is False
    assert any("scale_to_full" in error for error in report["errors"])
