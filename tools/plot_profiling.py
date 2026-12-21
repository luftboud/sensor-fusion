#!/usr/bin/env python3
"""Plot Predict/Update profiling metrics from CSV files.

Usage from the repository root:

    .venv/bin/python tools/plot_profiling.py \
        --steps docs/report/profiling_steps.csv \
        --breakdown docs/report/profiling_breakdown.csv \
        --out-dir docs/report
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
DEFAULT_STEPS = ROOT / "docs/report/profiling_steps.csv"
DEFAULT_BREAKDOWN = ROOT / "docs/report/profiling_breakdown.csv"
DEFAULT_OUT_DIR = ROOT / "docs/report"

CATEGORY_ORDER = [
    "givens_reduce_row",
    "RowNorm / CheckNumerics",
    "CorrectPosition (givens / concat / fma)",
    "operator* (6x6)",
    "hconcat & heap allocs",
    "Heap allocs & memset",
    "Other (sincos / setup)",
    "Other",
]

CATEGORY_COLORS = {
    "givens_reduce_row": "#2b5c8f",
    "RowNorm / CheckNumerics": "#d95f02",
    "CorrectPosition (givens / concat / fma)": "#4daf4a",
    "operator* (6x6)": "#984ea3",
    "hconcat & heap allocs": "#e7298a",
    "Heap allocs & memset": "#e41a1c",
    "Other (sincos / setup)": "#999999",
    "Other": "#bdbdbd",
}


def load_steps(path: Path) -> dict[tuple[str, str], dict[str, float]]:
    if not path.is_file():
        raise FileNotFoundError(f"Steps CSV not found: {path}")
    rows: dict[tuple[str, str], dict[str, float]] = {}
    with path.open(newline="") as handle:
        for row in csv.DictReader(handle):
            rows[(row["step"], row["matrices"])] = {
                "ir_per_call": float(row["ir_per_call"]),
            }
    if len(rows) != 4:
        raise ValueError(f"Expected 4 rows in {path}, got {len(rows)}")
    return rows


def load_breakdown(path: Path) -> dict[tuple[str, str], dict[str, float]]:
    if not path.is_file():
        raise FileNotFoundError(f"Breakdown CSV not found: {path}")
    data: dict[tuple[str, str], dict[str, float]] = {}
    with path.open(newline="") as handle:
        for row in csv.DictReader(handle):
            key = (row["step"], row["matrices"])
            data.setdefault(key, {})[row["category"]] = float(row["percent_ir"])
    return data


def plot_overview(steps: dict[tuple[str, str], dict[str, float]], out_path: Path) -> None:
    fig, ax_ir = plt.subplots(figsize=(6.4, 4.4))
    step_names = ["predict", "update"]
    labels = ["Predict", "Update"]
    x = np.arange(len(step_names))
    width = 0.34

    static_ir = [steps[(s, "static")]["ir_per_call"] for s in step_names]
    dynamic_ir = [steps[(s, "dynamic")]["ir_per_call"] for s in step_names]
    bars_s = ax_ir.bar(x - width / 2, static_ir, width, label="Static (PlanarEkf)", color="#2b5c8f")
    bars_d = ax_ir.bar(x + width / 2, dynamic_ir, width, label="Dynamic (PlanarEkfDynamic)", color="#d95f02")

    for bar in bars_s:
        h = bar.get_height()
        ax_ir.text(bar.get_x() + bar.get_width() / 2, h + 200, f"{h:,.0f}", ha="center", va="bottom", fontsize=9)
    for idx, bar in enumerate(bars_d):
        h = bar.get_height()
        ratio = dynamic_ir[idx] / static_ir[idx]
        ax_ir.text(
            bar.get_x() + bar.get_width() / 2,
            h + 200,
            f"{h:,.0f}\n({ratio:.2f}x)",
            ha="center",
            va="bottom",
            fontsize=9,
        )

    ax_ir.set_xticks(x, labels)
    ax_ir.set_ylabel("Instructions per call (Ir)")
    ax_ir.set_title("Predict and Update: Static vs Dynamic (callgrind Ir)")
    ax_ir.set_ylim(0, max(dynamic_ir) * 1.18)
    ax_ir.grid(True, axis="y", alpha=0.3)
    ax_ir.legend(loc="upper right", fontsize=8.5)

    fig.tight_layout()
    out_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_path, dpi=150)
    plt.close(fig)


def plot_breakdown(
    steps: dict[tuple[str, str], dict[str, float]],
    breakdown: dict[tuple[str, str], dict[str, float]],
    out_path: Path,
) -> None:
    variants = [
        ("update", "dynamic", "Dynamic Update"),
        ("update", "static", "Static Update"),
        ("predict", "dynamic", "Dynamic Predict"),
        ("predict", "static", "Static Predict"),
    ]
    y = np.arange(len(variants))
    fig, (ax_pct, ax_abs) = plt.subplots(1, 2, figsize=(12.5, 4.8), sharey=True)

    present_categories = [
        cat for cat in CATEGORY_ORDER if any(cat in breakdown[(s, m)] for s, m, _ in variants)
    ]

    left_pct = np.zeros(len(variants))
    left_abs = np.zeros(len(variants))
    for cat in present_categories:
        vals_pct = np.array([breakdown[(s, m)].get(cat, 0.0) for s, m, _ in variants])
        vals_abs = np.array(
            [breakdown[(s, m)].get(cat, 0.0) * 0.01 * steps[(s, m)]["ir_per_call"] for s, m, _ in variants]
        )
        color = CATEGORY_COLORS.get(cat, "#777777")
        bars_pct = ax_pct.barh(y, vals_pct, left=left_pct, height=0.56, label=cat, color=color)
        ax_abs.barh(y, vals_abs, left=left_abs, height=0.56, color=color)
        for idx, bar in enumerate(bars_pct):
            if vals_pct[idx] >= 10.0:
                ax_pct.text(
                    left_pct[idx] + vals_pct[idx] / 2,
                    bar.get_y() + bar.get_height() / 2,
                    f"{vals_pct[idx]:.1f}%",
                    ha="center",
                    va="center",
                    color="white",
                    fontsize=8,
                    fontweight="bold",
                )
        left_pct += vals_pct
        left_abs += vals_abs

    for idx, (s, m, _) in enumerate(variants):
        total_ir = steps[(s, m)]["ir_per_call"]
        ax_abs.text(total_ir + 200, y[idx], f"{total_ir:,.0f}", va="center", ha="left", fontsize=9)

    ax_pct.set_yticks(y, [label for _, _, label in variants])
    ax_pct.set_xlim(0, 100)
    ax_pct.set_xlabel("Share of instructions (%)")
    ax_pct.set_title("Relative instruction breakdown")
    ax_pct.grid(True, axis="x", alpha=0.3)

    ax_abs.set_xlim(0, max(steps[(s, m)]["ir_per_call"] for s, m, _ in variants) * 1.15)
    ax_abs.set_xlabel("Instructions per call (Ir)")
    ax_abs.set_title("Absolute instructions per call")
    ax_abs.grid(True, axis="x", alpha=0.3)

    handles, labels = ax_pct.get_legend_handles_labels()
    fig.legend(handles, labels, loc="lower center", ncol=4, fontsize=8.5, frameon=True)
    fig.suptitle("Where Predict and Update spend time (callgrind Ir)", fontsize=12, fontweight="bold")
    fig.tight_layout(rect=(0, 0.14, 1, 0.94))
    out_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_path, dpi=150)
    plt.close(fig)


def parse_arguments() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description=__doc__.split("\n\n")[0].strip(),
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    parser.add_argument("--steps", type=Path, default=DEFAULT_STEPS, help="steps CSV path")
    parser.add_argument("--breakdown", type=Path, default=DEFAULT_BREAKDOWN, help="breakdown CSV path")
    parser.add_argument("--out-dir", type=Path, default=DEFAULT_OUT_DIR, help="output directory for PNGs")
    return parser.parse_args()


def main() -> int:
    args = parse_arguments()
    steps = load_steps(args.steps)
    breakdown = load_breakdown(args.breakdown)
    plot_overview(steps, args.out_dir / "profiling_overview.png")
    plot_breakdown(steps, breakdown, args.out_dir / "profiling_breakdown.png")
    return 0


if __name__ == "__main__":
    sys.exit(main())
