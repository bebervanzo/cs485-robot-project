"""Reproduce paper's travel-time table using final world-pose distance.

Independent of ROS: run as a module from a source checkout or via ros2 run.
Every input row is an attempt, including retries and failures. Do not silently
combine separate runs or treat retries as independent trials.
"""
import argparse
import csv
import math
import statistics
from decimal import Decimal
from collections import defaultdict
from pathlib import Path


def collect(paths, tolerance=0.50):
    if not math.isfinite(tolerance) or tolerance < 0:
        raise ValueError("Tolerance must be finite and nonnegative")
    groups = defaultdict(lambda: {"times": [], "attempts": 0})
    for path in paths:
        with Path(path).open(newline="") as handle:
            for row in csv.DictReader(handle):
                robot = row["robot"]
                for kind in (robot, "Combined"):
                    groups[kind]["attempts"] += 1
                try:
                    error = math.hypot(float(row["world_x"]) - float(row["goal_x"]),
                                       float(row["world_y"]) - float(row["goal_y"]))
                    elapsed = float(row["sim_seconds"])
                except (ValueError, TypeError):
                    continue
                if error <= tolerance and math.isfinite(elapsed) and elapsed >= 0:
                    for kind in (robot, "Combined"):
                        groups[kind]["times"].append(Decimal(row["sim_seconds"]))
    return dict(groups)


def rows(groups):
    for robot in sorted(groups, key=lambda x: (x == "Combined", x)):
        group = groups[robot]
        times = group["times"]
        yield (robot, statistics.mean(times) if times else None,
               statistics.stdev(times) if len(times) > 1 else None,
               len(times), group["attempts"] - len(times), group["attempts"])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("files", nargs="+", type=Path, help="CSV files from explicitly chosen run(s)")
    parser.add_argument("--tolerance", default=0.50, type=float)
    parser.add_argument("--output", type=Path, help="Optional summary CSV")
    args = parser.parse_args()
    data = list(rows(collect(args.files, args.tolerance)))
    print(f"Retrospective ground-truth arrival tolerance: {args.tolerance:.2f} m")
    print("Robot       Mean(s)  Sample SD(s)   Within tolerance   Not within   Attempts")
    def fmt(x):
        return "n/a" if x is None else f"{x:.2f}"
    for robot, mean, sd, good, bad, attempts in data:
        print(f"{robot:10} {fmt(mean):>8} {fmt(sd):>13} {good:>18} {bad:>12} {attempts:>10}")
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        with args.output.open("w", newline="") as handle:
            writer = csv.writer(handle)
            writer.writerow(["robot", "mean_sim_seconds", "sample_sd_sim_seconds",
                             "within_tolerance", "not_within_tolerance", "attempts"])
            writer.writerows(data)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
