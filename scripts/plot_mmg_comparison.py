#!/usr/bin/env python3
"""Plot reproducible MMG maneuvering comparison CSVs."""
from __future__ import annotations
import argparse
import csv
from math import isfinite
from pathlib import Path
from typing import Any

_REQUIRED_COLUMNS = {
    "time_s", "x_m", "y_m", "heading_unwrapped_rad", "surge_mps",
    "sway_mps", "yaw_rate_radps", "rudder_angle_rad", "propeller_rps",
}


def load_trace_csv(path: Path) -> list[dict[str, float]]:
    """Read a maneuver CSV and validate the columns emitted by run_mmg_comparison.py."""
    if not path.is_file():
        raise FileNotFoundError(path)
    with path.open("r", newline="", encoding="utf-8") as handle:
        reader = csv.DictReader(handle)
        missing = _REQUIRED_COLUMNS - set(reader.fieldnames or [])
        if missing:
            raise ValueError(f"{path} is missing required columns: {sorted(missing)}")
        rows = [{name: float(row[name]) for name in _REQUIRED_COLUMNS} for row in reader]
    if len(rows) < 2:
        raise ValueError(f"{path} must contain at least two maneuver samples.")
    for index, row in enumerate(rows):
        if not all(isfinite(value) for value in row.values()):
            raise ValueError(f"{path} contains non-finite values at sample {index}.")
        if index and row["time_s"] <= rows[index - 1]["time_s"]:
            raise ValueError(f"{path} timestamps must be strictly increasing.")
    return rows


def _plot_mode(mode: str, run_dir: Path, output_dir: Path, plt: Any) -> list[Path]:
    mode_dir = run_dir / mode
    traces: dict[str, list[dict[str, float]]] = {
        "pymaneuvering": load_trace_csv(mode_dir / "pymaneuvering.csv"),
        "shipmmg": load_trace_csv(mode_dir / "shipmmg.csv"),
    }
    independent = mode_dir / "shipmmg_independent_zigzag.csv"
    if mode == "zigzag" and independent.is_file():
        traces["shipmmg_independent_zigzag"] = load_trace_csv(independent)

    output_dir.mkdir(parents=True, exist_ok=True)
    generated: list[Path] = []

    fig, ax = plt.subplots()
    for name, rows in traces.items():
        ax.plot([r["x_m"] for r in rows], [r["y_m"] for r in rows], label=name)
    ax.set_xlabel("East position [m]")
    ax.set_ylabel("North position [m]")
    ax.set_title(f"{mode.capitalize()} maneuver trajectory")
    ax.set_aspect("equal", adjustable="datalim")
    ax.grid(True)
    ax.legend()
    path = output_dir / f"{mode}_trajectory.png"
    fig.savefig(path, dpi=160, bbox_inches="tight")
    plt.close(fig)
    generated.append(path)

    state_specs = [
        ("heading_unwrapped_rad", 180.0 / 3.141592653589793, "Heading [deg]", "heading"),
        ("surge_mps", 1.0, "Surge speed [m/s]", "surge"),
        ("yaw_rate_radps", 180.0 / 3.141592653589793, "Yaw rate [deg/s]", "yaw_rate"),
        ("rudder_angle_rad", 180.0 / 3.141592653589793, "Rudder angle [deg]", "rudder"),
    ]
    for field, scale, ylabel, suffix in state_specs:
        fig, ax = plt.subplots()
        for name, rows in traces.items():
            ax.plot([r["time_s"] for r in rows], [r[field] * scale for r in rows], label=name)
        ax.set_xlabel("Time [s]")
        ax.set_ylabel(ylabel)
        ax.set_title(f"{mode.capitalize()} maneuver: {ylabel}")
        ax.grid(True)
        ax.legend()
        path = output_dir / f"{mode}_{suffix}.png"
        fig.savefig(path, dpi=160, bbox_inches="tight")
        plt.close(fig)
        generated.append(path)
    return generated


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run-dir", type=Path, required=True, help="One run directory created by run_mmg_comparison.py.")
    parser.add_argument("--output-dir", type=Path, default=None)
    parser.add_argument("--modes", nargs="+", choices=["straight", "turning", "zigzag"], default=["straight", "turning", "zigzag"])
    args = parser.parse_args()
    if not args.run_dir.is_dir():
        parser.error(f"Run directory does not exist: {args.run_dir}")
    output_dir = args.output_dir or args.run_dir / "plots"
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        parser.error("Install plotting dependencies with uv sync --extra visualization.")
    generated = []
    for mode in args.modes:
        generated.extend(_plot_mode(mode, args.run_dir, output_dir, plt))
    for path in generated:
        print(path)
    print(f"Generated {len(generated)} plots in {output_dir}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
