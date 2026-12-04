#!/usr/bin/env python3
"""Plot the trajectory recorded by the robot simulator CSV output.

The C++ simulator can emit a headered CSV with the columns ``time,x,y,theta``.
This script reads that file and draws the planar trajectory together with the
per-channel time series, then saves the result as a PNG.
"""
from __future__ import annotations

import argparse
import csv
import os
import sys

import matplotlib

# Headless-safe default so ``uv run`` works on servers / WSL without a display.
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

REQUIRED_COLUMNS = ("time", "x", "y", "theta")


def load(path: str) -> tuple[list[float], list[float], list[float], list[float]]:
    """Read the CSV and return (time, x, y, theta) as float lists."""
    with open(path, newline="") as f:
        reader = csv.DictReader(f)
        fieldnames = reader.fieldnames or []
        missing = [name for name in REQUIRED_COLUMNS if name not in fieldnames]
        if missing:
            raise ValueError(f"CSV is missing required columns: {missing}")

        time: list[float] = []
        x: list[float] = []
        y: list[float] = []
        theta: list[float] = []
        for row in reader:
            try:
                time.append(float(row["time"]))
                x.append(float(row["x"]))
                y.append(float(row["y"]))
                theta.append(float(row["theta"]))
            except (TypeError, ValueError):
                raise ValueError(
                    f"malformed numeric data near line {reader.line_num}"
                ) from None
    return time, x, y, theta


def plot(time, x, y, theta, output: str) -> None:
    fig, axes = plt.subplots(
        nrows=2,
        ncols=1,
        figsize=(10, 8),
        gridspec_kw={"height_ratios": [2, 1]},
    )

    traj_ax = axes[0]
    traj_ax.plot(x, y, "-o", markersize=2, label="trajectory")
    traj_ax.axhline(0, color="gray", linewidth=0.8)
    traj_ax.axvline(0, color="gray", linewidth=0.8)
    traj_ax.plot(x[0], y[0], "o", markersize=8, color="green", label="start")
    traj_ax.plot(x[-1], y[-1], "s", markersize=8, color="red", label="end")
    traj_ax.set_xlabel("x [m]")
    traj_ax.set_ylabel("y [m]")
    traj_ax.set_title("Robot trajectory")
    traj_ax.axis("equal")
    traj_ax.legend()

    series_ax = axes[1]
    series_ax.plot(time, x, label="x [m]")
    series_ax.plot(time, y, label="y [m]")
    series_ax.plot(time, theta, label="theta [rad]")
    series_ax.set_xlabel("time [s]")
    series_ax.set_ylabel("value")
    series_ax.legend()

    fig.tight_layout()
    fig.savefig(output, dpi=120)


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(
        description="Plot the trajectory recorded by the robot simulator CSV output.",
    )
    parser.add_argument("input", help="Input CSV produced by the simulator")
    parser.add_argument(
        "-o",
        "--output",
        default="trajectory.png",
        help="Output PNG path (default: trajectory.png)",
    )
    args = parser.parse_args(argv)

    try:
        time, x, y, theta = load(args.input)
    except FileNotFoundError:
        print(f"Error: file not found: {args.input}", file=sys.stderr)
        return 1
    except ValueError as e:
        print(f"Error: {e}", file=sys.stderr)
        return 1

    if not x:
        print("Error: the CSV contains no data rows.", file=sys.stderr)
        return 1

    output_path = os.path.abspath(args.output)
    plot(time, x, y, theta, output_path)
    print(f"Saved plot to {output_path} ({len(x)} samples).")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
