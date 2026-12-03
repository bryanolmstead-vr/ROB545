#!/usr/bin/env python3
"""Plot desired and measured TCP trajectories from a servo tracking CSV.

Usage:
    python3 plotter.py <csv_filename> [min_time_s] [max_time_s]

CSV files are assumed to be in ~/ROB545/results unless an absolute path is
provided. Time is shifted so the first CSV sample is t=0; time limits are
inclusive and relative to that sample.
"""

import argparse
import csv
from pathlib import Path
import sys

import matplotlib.pyplot as plt
import numpy as np


RESULTS_DIR = Path.home() / "ROB545" / "results"
REQUIRED_COLUMNS = (
    "time_s",
    "target_x_m", "target_y_m", "target_z_m",
    "tcp_x_m", "tcp_y_m", "tcp_z_m",
)
AXES = ("x", "y", "z")
ERROR_COLORS = {"x": "tab:blue", "y": "tab:orange", "z": "tab:green"}


def parse_args():
    parser = argparse.ArgumentParser(
        description=(
            "Plot XYZ desired/TCP trajectories and tracking errors from a "
            "servo CSV in ~/ROB545/results."
        )
    )
    parser.add_argument("csv_filename", help="CSV filename in ~/ROB545/results")
    parser.add_argument(
        "min_time", nargs="?", type=float,
        help="optional minimum time in seconds",
    )
    parser.add_argument(
        "max_time", nargs="?", type=float,
        help="optional maximum time in seconds",
    )
    return parser.parse_args()


def load_csv(csv_path):
    with csv_path.open("r", newline="") as csv_file:
        reader = csv.DictReader(csv_file)
        if reader.fieldnames is None:
            raise ValueError("CSV is empty or has no header row")

        missing = [name for name in REQUIRED_COLUMNS if name not in reader.fieldnames]
        if missing:
            raise ValueError("CSV is missing required columns: " + ", ".join(missing))

        data = {name: [] for name in REQUIRED_COLUMNS}
        for line_number, row in enumerate(reader, start=2):
            try:
                for name in REQUIRED_COLUMNS:
                    data[name].append(float(row[name]))
            except (TypeError, ValueError) as exc:
                raise ValueError(
                    f"Invalid or missing numeric value on CSV line {line_number}"
                ) from exc

    if not data["time_s"]:
        raise ValueError("CSV contains a header but no data rows")
    return {name: np.asarray(values, dtype=float) for name, values in data.items()}


def set_spatial_limits(ax, horizontal, vertical):
    """Fit both spatial axes to their data, with a small border."""
    for setter, values in (
        (ax.set_xlim, horizontal),
        (ax.set_ylim, vertical),
    ):
        low = float(np.min(values))
        high = float(np.max(values))
        span = high - low
        padding = 0.05 * max(span, 0.01)
        setter(low - padding, high + padding)
    ax.set_aspect("equal", adjustable="box")


def make_trajectory_plot(data, horizontal_axis, vertical_axis):
    fig, ax = plt.subplots()
    target_h = data[f"target_{horizontal_axis}_m"]
    target_v = data[f"target_{vertical_axis}_m"]
    tcp_h = data[f"tcp_{horizontal_axis}_m"]
    tcp_v = data[f"tcp_{vertical_axis}_m"]

    ax.plot(target_h, target_v, color="red", label="Desired")
    ax.plot(tcp_h, tcp_v, color="blue", label="TCP")
    ax.set_xlabel(f"{horizontal_axis.upper()} position (m)")
    ax.set_ylabel(f"{vertical_axis.upper()} position (m)")
    ax.set_title(f"{horizontal_axis.upper()}-{vertical_axis.upper()} Trajectory")
    ax.legend()
    set_spatial_limits(
        ax,
        np.concatenate((target_h, tcp_h)),
        np.concatenate((target_v, tcp_v)),
    )
    fig.tight_layout()


def make_error_plot(data, axis):
    fig, ax = plt.subplots()
    error = data[f"tcp_{axis}_m"] - data[f"target_{axis}_m"]
    ax.plot(
        data["time_s"], error,
        color=ERROR_COLORS[axis],
        label=f"e_{axis} = TCP - desired",
    )
    ax.axhline(0.0, color="black", linewidth=0.8, linestyle="--")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Position error (m)")
    ax.set_title(f"{axis.upper()} Tracking Error")
    ax.grid(True, alpha=0.3)
    ax.legend()
    return fig, ax


def make_xyz_error_plot(data):
    fig, ax = plt.subplots()
    for axis in AXES:
        error = data[f"tcp_{axis}_m"] - data[f"target_{axis}_m"]
        ax.plot(
            data["time_s"], error,
            color=ERROR_COLORS[axis],
            label=f"e_{axis}",
        )
    ax.axhline(0.0, color="black", linewidth=0.8, linestyle="--")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Position error (m)")
    ax.set_title("XYZ Tracking Error")
    ax.grid(True, alpha=0.3)
    ax.legend()
    fig.tight_layout()
    return fig, ax


def main():
    args = parse_args()
    csv_path = Path(args.csv_filename).expanduser()
    if not csv_path.is_absolute():
        csv_path = RESULTS_DIR / csv_path

    if args.min_time is not None and args.max_time is not None:
        if args.min_time > args.max_time:
            print("Error: min_time must be less than or equal to max_time", file=sys.stderr)
            return 2

    try:
        data = load_csv(csv_path)
    except (OSError, ValueError) as exc:
        print(f"Error: {exc}", file=sys.stderr)
        return 2

    # CSV timestamps use simulation time. Rebase the trial so its first sample
    # is t=0, and interpret optional limits in that relative time.
    data["time_s"] = data["time_s"] - data["time_s"][0]

    min_time = float(data["time_s"][0]) if args.min_time is None else args.min_time
    max_time = float(data["time_s"][-1]) if args.max_time is None else args.max_time
    selected = (data["time_s"] >= min_time) & (data["time_s"] <= max_time)
    if not np.any(selected):
        print(
            f"Error: no CSV samples fall in the requested range "
            f"[{min_time:g}, {max_time:g}] s",
            file=sys.stderr,
        )
        return 2

    data = {name: values[selected] for name, values in data.items()}
    print(
        f"Plotting {csv_path} ({len(data['time_s'])} samples, "
        f"{data['time_s'][0]:.3f} to {data['time_s'][-1]:.3f} s)"
    )

    for horizontal, vertical in (("x", "y"), ("y", "z"), ("x", "z")):
        make_trajectory_plot(data, horizontal, vertical)

    time_figures = []
    for axis in AXES:
        fig, ax = make_error_plot(data, axis)
        time_figures.append((fig, ax))
    xyz_fig, xyz_ax = make_xyz_error_plot(data)

    # Keep time plots on exactly the selected interval.
    start = float(data["time_s"][0])
    end = float(data["time_s"][-1])
    if start == end:
        padding = 0.5
        start -= padding
        end += padding
    for fig, ax in time_figures:
        ax.set_xlim(start, end)
        fig.tight_layout()
    xyz_ax.set_xlim(start, end)
    xyz_fig.tight_layout()

    plt.show()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
