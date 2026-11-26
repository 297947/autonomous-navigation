from __future__ import annotations

import csv
import importlib.util
from pathlib import Path

import numpy as np


SCRIPT_PATH = Path(__file__).resolve().parents[1] / "scripts" / "run_colav_mmg_smoke.py"
SPEC = importlib.util.spec_from_file_location("run_colav_mmg_smoke", SCRIPT_PATH)
assert SPEC is not None and SPEC.loader is not None
SMOKE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(SMOKE)


def _record(control: list[float]) -> dict:
    return {
        "timestamp": 0.0,
        "state": np.asarray([1.0, 2.0, 0.3, 3.5, 0.0, 0.0]),
        "input": np.asarray(control, dtype=float),
        "references": np.asarray([0.0, 0.0, 0.3, 3.5, 0.0, 0.0, 0.0, 0.0, 0.0]),
        "active": True,
    }


def test_mmg_own_ship_actuator_columns_are_written(tmp_path: Path) -> None:
    output = tmp_path / "own_ship.csv"
    SMOKE.write_ship_csv(output, [_record([0.1, 3.9])], include_mmg_controls=True)

    with output.open(newline="", encoding="utf-8") as handle:
        row = next(csv.DictReader(handle))

    assert float(row["rudder_rad"]) == 0.1
    assert float(row["propeller_rps"]) == 3.9


def test_non_mmg_target_forces_are_not_mislabeled_as_mmg_actuators(tmp_path: Path) -> None:
    output = tmp_path / "target_ship.csv"
    SMOKE.write_ship_csv(output, [_record([1897.0, 0.0, 0.0])], include_mmg_controls=False)

    with output.open(newline="", encoding="utf-8") as handle:
        row = next(csv.DictReader(handle))

    assert row["rudder_rad"] == ""
    assert row["propeller_rps"] == ""
