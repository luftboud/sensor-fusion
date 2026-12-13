#!/usr/bin/env python3
"""Plot KITTI reference, C++ EKF, and raw GNSS trajectories on one figure.

Usage from the repository root:

    .venv/bin/python tools/plot_trajectories.py \
        --estimates build/report/kitti/kitti_estimates.csv \
        --gnss build/report/kitti/gnss_full.csv \
        --oxts data/kitti/2011_09_26/2011_09_26_drive_0009_sync/oxts \
        --out docs/report/trajectories.png
"""

from __future__ import annotations

import argparse
import csv
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
EARTH_RADIUS_M = 6_378_137.0

DEFAULT_ESTIMATES   = ROOT / "build/report/kitti/kitti_estimates.csv"
DEFAULT_GNSS        = ROOT / "build/report/kitti/gnss_full.csv"
DEFAULT_OXTS        = ROOT / "data/kitti/2011_09_26/2011_09_26_drive_0009_sync/oxts"
DEFAULT_OUT         = ROOT / "docs/report/trajectories.png"


def load_oxts_reference(oxts_dir: Path) -> tuple[np.ndarray, np.ndarray]:
    data_dir = oxts_dir / "data"
    if not data_dir.is_dir():
        raise FileNotFoundError(f"OXTS data directory not found: {data_dir}")
    files = sorted(data_dir.glob("*.txt"))
    if not files:
        raise ValueError(f"No OXTS data files found in: {data_dir}")

    lat_deg = []
    lon_deg = []
    for path in files:
        parts = path.read_text().split()
        if len(parts) < 2:
            raise ValueError(f"Unexpected OXTS row format in {path}")
        lat_deg.append(float(parts[0]))
        lon_deg.append(float(parts[1]))

    lat = np.radians(np.asarray(lat_deg, dtype=float))
    lon = np.radians(np.asarray(lon_deg, dtype=float))
    east = EARTH_RADIUS_M * np.cos(lat[0]) * (lon - lon[0])
    north = EARTH_RADIUS_M * (lat - lat[0])
    return east, north


def load_csv_positions(path: Path) -> tuple[np.ndarray, np.ndarray]:
    if not path.is_file():
        raise FileNotFoundError(f"CSV file not found: {path}")
    east: list[float] = []
    north: list[float] = []
    with path.open(newline="") as handle:
        reader = csv.DictReader(handle)
        if reader.fieldnames is None or "east" not in reader.fieldnames or "north" not in reader.fieldnames:
            raise ValueError(f"CSV file missing 'east'/'north' columns: {path}")
        for row in reader:
            east.append(float(row["east"]))
            north.append(float(row["north"]))
    if not east:
        raise ValueError(f"CSV file contains no data rows: {path}")
    return np.asarray(east, dtype=float), np.asarray(north, dtype=float)


def plot_trajectories(
    ref_east: np.ndarray,
    ref_north: np.ndarray,
    ekf_east: np.ndarray,
    ekf_north: np.ndarray,
    gnss_east: np.ndarray,
    gnss_north: np.ndarray,
    out_path: Path,
) -> None:
    fig, ax = plt.subplots(figsize=(7, 6))
    ax.plot(ref_east, ref_north, "k", linewidth=1.6, label="reference")
    ax.plot(ekf_east, ekf_north, linewidth=1.5, label="EKF (C++)")
    ax.plot(gnss_east, gnss_north, ".", markersize=5, label="raw GNSS")
    ax.set_aspect("equal", adjustable="box")
    ax.set_xlabel("east, m")
    ax.set_ylabel("north, m")
    ax.set_title("KITTI trajectories")
    ax.grid(True, alpha=0.3)
    ax.legend()
    fig.tight_layout()

    out_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_path, dpi=150)
    plt.close(fig)


def parse_arguments() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description=__doc__.split("\n\n")[0].strip(),
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    parser.add_argument(
        "--estimates",
        type=Path,
        default=DEFAULT_ESTIMATES,
        help="path to kitti_estimates.csv (default: %(default)s)",
    )
    parser.add_argument(
        "--gnss",
        type=Path,
        default=DEFAULT_GNSS,
        help="path to raw GNSS CSV (default: %(default)s)",
    )
    parser.add_argument(
        "--oxts",
        type=Path,
        default=DEFAULT_OXTS,
        help="path to KITTI OXTS directory (default: %(default)s)",
    )
    parser.add_argument(
        "--out",
        type=Path,
        default=DEFAULT_OUT,
        help="output PNG path (default: %(default)s)",
    )
    return parser.parse_args()


def main() -> int:
    args = parse_arguments()
    ref_east, ref_north = load_oxts_reference(args.oxts)
    ekf_east, ekf_north = load_csv_positions(args.estimates)
    gnss_east, gnss_north = load_csv_positions(args.gnss)
    plot_trajectories(
        ref_east,
        ref_north,
        ekf_east,
        ekf_north,
        gnss_east,
        gnss_north,
        args.out,
    )
    return 0

if __name__ == "__main__":
    sys.exit(main())
