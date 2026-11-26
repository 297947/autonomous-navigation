from pathlib import Path
import pytest
from scripts.plot_mmg_comparison import load_trace_csv

def test_load_trace_csv_validates_and_reads_required_columns(tmp_path: Path):
    path = tmp_path / "trace.csv"
    path.write_text(
        "time_s,x_m,y_m,heading_unwrapped_rad,surge_mps,sway_mps,yaw_rate_radps,rudder_angle_rad,propeller_rps\n"
        "0,0,0,0,5,0,0,0,0.8\n"
        "1,5,0,0,5,0,0,0,0.8\n",
        encoding="utf-8",
    )
    rows = load_trace_csv(path)
    assert len(rows) == 2
    assert rows[1]["time_s"] == pytest.approx(1.0)
    assert rows[1]["surge_mps"] == pytest.approx(5.0)

def test_load_trace_csv_rejects_missing_columns(tmp_path: Path):
    path = tmp_path / "bad.csv"
    path.write_text("time_s,x_m\n0,0\n", encoding="utf-8")
    with pytest.raises(ValueError, match="missing required columns"):
        load_trace_csv(path)

def test_load_trace_csv_rejects_empty_file(tmp_path: Path):
    path = tmp_path / "empty.csv"
    path.write_text(
        "time_s,x_m,y_m,heading_unwrapped_rad,surge_mps,sway_mps,yaw_rate_radps,rudder_angle_rad,propeller_rps\n",
        encoding="utf-8",
    )
    with pytest.raises(ValueError, match="no maneuver samples"):
        load_trace_csv(path)
