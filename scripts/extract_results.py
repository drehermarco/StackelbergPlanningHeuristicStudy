#!/usr/bin/env python3
"""Extract coverage, Pareto-frontier, and cost-deviation results as CSV."""

from __future__ import annotations

import argparse
import csv
import re
from pathlib import Path

FRONTIER_SIZE_RE = re.compile(r"^Pareto-frontier size:\s*(\d+)\s*$", re.MULTILINE)
FRONTIER_RE = re.compile(r"^Pareto-frontier:\s*(.*?)\s*$", re.MULTILINE)
POINT_RE = re.compile(r"\((-?\d+)\s*,\s*(-?\d+)\)")
TOTAL_TIME_RE = re.compile(
    r"^Total time:\s*([0-9]+(?:\.[0-9]+)?(?:e[+-]?\d+)?)s\s*$",
    re.MULTILINE | re.IGNORECASE,
)
OPTIMAL_ENGINE_SECTION_RE = re.compile(
    r"^Optimal engine:[ \t]*$([\s\S]*?)(?=^[A-Za-z][A-Za-z _-]*:[ \t]*$|\Z)",
    re.MULTILINE,
)
EXPANDED_STATES_RE = re.compile(
    r"^Expanded\s+(\d+)\s+state\(s\)\.[ \t]*$", re.MULTILINE
)
PEAK_MEMORY_RE = re.compile(
    r"^Peak memory:\s*([0-9]+(?:\.[0-9]+)?)\s*KB\s*$", re.MULTILINE
)

ADMISSIBLE = ("blind", "sym", "deadcut", "deadpdb", "hmax", "ipdb", "lmcut", "mas")
INADMISSIBLE = ("add", "cea", "cg", "ff", "goalcount")
DOMAINS = (
    ("logistics", 140),
    ("nomystery", 128),
    ("pentesting", 234),
    ("rovers", 112),
    ("tpp", 130),
    ("transport", 140),
    ("visitall", 134),
)


def canonical_path(path: Path) -> tuple[str, ...]:
    domain = re.sub(r"-driving$", "", path.parts[0])
    return (domain, *path.parts[1:])


def parse_result(path: Path) -> dict:
    text = path.read_text(errors="replace")
    frontier_size = FRONTIER_SIZE_RE.search(text)
    frontier = FRONTIER_RE.search(text)
    total_time = TOTAL_TIME_RE.search(text)
    optimal_engine_section = OPTIMAL_ENGINE_SECTION_RE.search(text)
    expanded_states = (
        EXPANDED_STATES_RE.search(optimal_engine_section.group(1))
        if optimal_engine_section
        else None
    )
    peak_memory = PEAK_MEMORY_RE.search(text)
    return {
        "frontier_size": int(frontier_size.group(1)) if frontier_size else None,
        "total_time": float(total_time.group(1)) if total_time else None,
        "optimal_engine_expanded_states": (
            int(expanded_states.group(1)) if expanded_states else None
        ),
        "peak_memory": float(peak_memory.group(1)) if peak_memory else None,
        "frontier": (
            [tuple(map(int, point)) for point in POINT_RE.findall(frontier.group(1))]
            if frontier
            else None
        ),
    }


def load_results(root: Path, heuristic: str) -> dict[Path, dict]:
    folder = root / heuristic / "robust-aaai21"
    if not folder.is_dir():
        return {}
    return {
        canonical_path(path.relative_to(folder)): parse_result(path)
        for path in folder.rglob("*.out")
    }


def average(values: list[float]) -> float | None:
    return sum(values) / len(values) if values else None


def format_value(value: float | int | None) -> str:
    if value is None:
        return ""
    if isinstance(value, float):
        return f"{value:.3f}"
    return str(value)


def frontier_deviations(candidate: dict, reference: dict) -> list[int]:
    if candidate["frontier"] is None or reference["frontier"] is None:
        return []
    candidate_by_attacker = dict(candidate["frontier"])
    reference_by_attacker = dict(reference["frontier"])
    return [
        candidate_by_attacker[cost] - reference_by_attacker[cost]
        for cost in candidate_by_attacker.keys() & reference_by_attacker.keys()
    ]


def frontier_statistics(results: dict[Path, dict]) -> tuple[float | None, int | None]:
    sizes = [
        result["frontier_size"]
        for result in results.values()
        if result["frontier_size"] is not None
    ]
    return average(sizes), max(sizes) if sizes else None


def metric_average(results: dict[Path, dict], metric: str) -> float | None:
    return average(
        [
            result[metric]
            for result in results.values()
            if result["frontier"] is not None and result[metric] is not None
        ]
    )


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Extract heuristic result tables as one CSV file."
    )
    parser.add_argument(
        "--results-root",
        type=Path,
        default=Path("results/stackelberg-results-baseline"),
        help="root containing heuristic result directories",
    )
    parser.add_argument(
        "--output",
        type=Path,
        default=Path("heuristic-results.csv"),
        help="output CSV path",
    )
    args = parser.parse_args()

    all_results = {
        heuristic: load_results(args.results_root, heuristic)
        for heuristic in ADMISSIBLE + INADMISSIBLE
    }

    optimal_by_instance: dict[Path, dict] = {}
    for heuristic in ADMISSIBLE:
        for relative_path, result in all_results[heuristic].items():
            if result["frontier"] is not None and relative_path not in optimal_by_instance:
                optimal_by_instance[relative_path] = result

    inadmissible_by_instance: dict[Path, dict] = {}
    for heuristic in INADMISSIBLE:
        for relative_path, result in all_results[heuristic].items():
            if (
                result["frontier"] is not None
                and relative_path not in inadmissible_by_instance
            ):
                inadmissible_by_instance[relative_path] = result

    rows = []
    domain_paths = {
        domain: {
            path
            for path in optimal_by_instance
            if path and path[0] == domain
        }
        for domain, _ in DOMAINS
    }
    for heuristic in INADMISSIBLE:
        for domain, _ in DOMAINS:
            domain_paths[domain].update(
                path
                for path in all_results[heuristic]
                if path and path[0] == domain
            )

    for domain, instances in DOMAINS:
        paths = domain_paths[domain]
        row = {
            "domain": domain,
            "instances": instances,
        }
        optimal_domain = {
            path: result
            for path, result in optimal_by_instance.items()
            if path in paths
        }
        optimal_avg, optimal_max = frontier_statistics(optimal_domain)
        row["optimal_frontier_avg"] = format_value(optimal_avg)
        row["optimal_frontier_max"] = format_value(optimal_max)
        inadmissible_domain = {
            path: result
            for path, result in inadmissible_by_instance.items()
            if path in paths
        }
        inadmissible_avg, inadmissible_max = frontier_statistics(
            inadmissible_domain
        )
        row["inadmissible_frontier_avg"] = format_value(inadmissible_avg)
        row["inadmissible_frontier_max"] = format_value(inadmissible_max)

        for heuristic in ADMISSIBLE:
            solved = sum(
                path in all_results[heuristic]
                and all_results[heuristic][path]["frontier"] is not None
                for path in paths
            )
            row[f"{heuristic}_coverage"] = solved
            heuristic_results = {
                path: result
                for path, result in all_results[heuristic].items()
                if path in paths
            }
            for metric in (
                "total_time",
                "optimal_engine_expanded_states",
                "peak_memory",
            ):
                row[f"{heuristic}_{metric}_avg"] = format_value(
                    metric_average(heuristic_results, metric)
                )

        for heuristic in INADMISSIBLE:
            results = {
                path: result
                for path, result in all_results[heuristic].items()
                if path in paths
            }
            deviations = [
                deviation
                for path, result in results.items()
                if path in optimal_by_instance
                for deviation in frontier_deviations(
                    result, optimal_by_instance[path]
                )
            ]
            row[f"{heuristic}_coverage"] = sum(
                result["frontier"] is not None for result in results.values()
            )
            for metric in (
                "total_time",
                "optimal_engine_expanded_states",
                "peak_memory",
            ):
                row[f"{heuristic}_{metric}_avg"] = format_value(
                    metric_average(results, metric)
                )
            row[f"{heuristic}_deviation"] = format_value(average(deviations))
        rows.append(row)

    total = {"domain": "overall", "instances": sum(total for _, total in DOMAINS)}
    optimal_avg, optimal_max = frontier_statistics(optimal_by_instance)
    total["optimal_frontier_avg"] = format_value(optimal_avg)
    total["optimal_frontier_max"] = format_value(optimal_max)
    inadmissible_avg, inadmissible_max = frontier_statistics(inadmissible_by_instance)
    total["inadmissible_frontier_avg"] = format_value(inadmissible_avg)
    total["inadmissible_frontier_max"] = format_value(inadmissible_max)
    for heuristic in ADMISSIBLE:
        total[f"{heuristic}_coverage"] = sum(
            result["frontier"] is not None
            for result in all_results[heuristic].values()
        )
        for metric in (
            "total_time",
            "optimal_engine_expanded_states",
            "peak_memory",
        ):
            total[f"{heuristic}_{metric}_avg"] = format_value(
                metric_average(all_results[heuristic], metric)
            )
    for heuristic in INADMISSIBLE:
        results = all_results[heuristic]
        total[f"{heuristic}_coverage"] = sum(
            result["frontier"] is not None for result in results.values()
        )
        for metric in (
            "total_time",
            "optimal_engine_expanded_states",
            "peak_memory",
        ):
            total[f"{heuristic}_{metric}_avg"] = format_value(
                metric_average(results, metric)
            )
        deviations = [
            deviation
            for path, result in results.items()
            if path in optimal_by_instance
            for deviation in frontier_deviations(result, optimal_by_instance[path])
        ]
        total[f"{heuristic}_deviation"] = format_value(average(deviations))
    rows.append(total)

    fieldnames = list(rows[0])
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open("w", newline="") as output:
        writer = csv.DictWriter(output, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)
    print(f"Wrote {args.output}")


if __name__ == "__main__":
    main()
