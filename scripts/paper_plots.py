#!/usr/bin/env python3
"""Plot overall resource metrics at 40% and 80% coverage thresholds."""

from __future__ import annotations

import argparse
import csv
from pathlib import Path

ADMISSIBLE = ("blind", "sym", "deadcut", "deadpdb", "hmax", "ipdb", "lmcut", "mas")
INADMISSIBLE = ("add", "cea", "cg", "ff", "goalcount")
HEURISTICS = ADMISSIBLE + INADMISSIBLE
RESOURCE_METRICS = (
    ("total_time_avg", "Average runtime (s)"),
    (
        "optimal_engine_expanded_states_avg",
        "Average expanded states",
    ),
    ("peak_memory_avg", "Average peak memory (MiB)"),
)


def metric_value(row: dict[str, str], column: str) -> float | None:
    raw_value = row.get(column, "")
    if not raw_value:
        return None
    value = float(raw_value)
    return value / 1024 if column.endswith("_peak_memory_avg") else value


def log_bar_bottom(values: list[float | None]) -> float:
    positive = [value for value in values if value is not None and value > 0]
    return min(positive) / 10 if positive else 1.0


def selected_heuristics(
    row: dict[str, str], coverage_ratio: float
) -> tuple[str, ...]:
    coverages = {
        heuristic: int(row[f"{heuristic}_coverage"])
        for heuristic in HEURISTICS
    }
    best_coverage = max(coverages.values())
    return tuple(
        heuristic
        for heuristic in HEURISTICS
        if coverages[heuristic] >= coverage_ratio * best_coverage
    )


def plot_threshold_comparison(
    row: dict[str, str],
    metric: str,
    metric_label: str,
    output_path: Path,
    linear: bool,
) -> None:
    try:
        import matplotlib.pyplot as plt
        from matplotlib.ticker import LogLocator
    except ImportError as error:
        raise SystemExit(
            "matplotlib is required; install it with "
            "`python3 -m pip install matplotlib`."
        ) from error

    figure, axes = plt.subplots(
        1, 2, figsize=(14, 5), squeeze=False, sharey=True
    )
    for axis, coverage_ratio in zip(axes.flat, (0.4, 0.8)):
        selected = selected_heuristics(row, coverage_ratio)
        if metric == "optimal_engine_expanded_states_avg":
            selected = tuple(heuristic for heuristic in selected if heuristic != "sym")
        values = [metric_value(row, f"{heuristic}_{metric}") for heuristic in selected]
        use_log = not linear and any(
            value is not None and value > 0 for value in values
        )
        bottom = log_bar_bottom(values) if use_log else 0
        bars = axis.bar(
            [heuristic.upper() for heuristic in selected],
            [max(0, value - bottom) if value is not None else 0 for value in values],
            bottom=bottom,
        )
        axis.set_title(f"Coverage >= {coverage_ratio:.0%} of best")
        axis.set_ylabel(metric_label)
        axis.tick_params(axis="x", labelrotation=45)
        axis.grid(axis="y", which="major", alpha=0.3)
        axis.grid(axis="y", which="minor", visible=False)
        if use_log:
            axis.set_yscale("log")
            axis.set_ylim(bottom=bottom)
            axis.yaxis.set_major_locator(LogLocator(base=10, subs=(1.0,)))
        axis.yaxis.tick_left()
        axis.yaxis.set_label_position("left")
        axis.tick_params(
            axis="y",
            which="both",
            labelleft=True,
            labelright=False,
        )
        for bar, value in zip(bars, values):
            if value is not None:
                axis.annotate(
                    f"{value:.3g}",
                    (bar.get_x() + bar.get_width() / 2, value),
                    ha="center",
                    va="bottom",
                    fontsize=8,
                    xytext=(0, 3),
                    textcoords="offset points",
                )

    if metric == "peak_memory_avg" and not linear:
        selected = set(selected_heuristics(row, 0.4))
        memory_values = [
            metric_value(row, f"{heuristic}_{metric}")
            for heuristic in selected
        ]
        memory_values = [value for value in memory_values if value is not None]
        if memory_values:
            axes[0, 0].set_ylim(
                min(memory_values) * 0.9,
                max(memory_values) * 1.05,
            )
        memory_ticks = (
            900,
            1000,
            1100,
            1200,
            1300,
            1400,
        )
        memory_labels = (
            "900",
            "1,000",
            "1,100",
            "1,200",
            "1,300",
            "1,400",
        )
        axes[0, 0].set_yticks(memory_ticks, labels=memory_labels)

    figure.suptitle(f"Overall {metric_label}: 40% vs. 80% coverage filters")
    figure.tight_layout()
    figure.subplots_adjust(top=0.86)
    figure.savefig(output_path, dpi=180)
    plt.close(figure)


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Create overall resource plots at 40% and 80% coverage."
    )
    parser.add_argument(
        "--input",
        type=Path,
        default=Path("heuristic-results.csv"),
        help="CSV generated by extract_heuristic_results_csv.py",
    )
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=Path("overall-resource-plots-by-coverage"),
        help="directory containing one subfolder per metric",
    )
    parser.add_argument(
        "--linear",
        action="store_true",
        help="use linear axes for runtime, states, and memory",
    )
    args = parser.parse_args()

    if not args.input.is_file():
        parser.error(f"input CSV does not exist: {args.input}")
    with args.input.open(newline="") as input_file:
        rows = {row["domain"]: row for row in csv.DictReader(input_file)}
    if "overall" not in rows:
        parser.error("input CSV must contain an 'overall' row")
    metrics = RESOURCE_METRICS
    missing_columns = [
        f"{heuristic}_{column}"
        for heuristic in HEURISTICS
        for column in (
            "coverage",
            "total_time_avg",
            "optimal_engine_expanded_states_avg",
            "peak_memory_avg",
        )
        if f"{heuristic}_{column}" not in rows["overall"]
    ]
    if missing_columns:
        parser.error(f"input CSV is missing columns: {', '.join(missing_columns)}")

    args.output_dir.mkdir(parents=True, exist_ok=True)
    plot_count = 0
    for metric, metric_label in metrics:
        metric_name = (
            metric.removesuffix("_avg")
            .replace("total_time", "runtime")
            .replace(
                "optimal_engine_expanded_states",
                "optimal-engine-expanded-states",
            )
            .replace("peak_memory", "memory")
        )
        metric_dir = args.output_dir / metric_name
        metric_dir.mkdir(parents=True, exist_ok=True)
        plot_threshold_comparison(
            rows["overall"],
            metric,
            metric_label,
            metric_dir / "coverage-040-vs-080.png",
            args.linear,
        )
        plot_count += 1
    print(f"Wrote {plot_count} 40% vs. 80% coverage plots under {args.output_dir}")


if __name__ == "__main__":
    main()
