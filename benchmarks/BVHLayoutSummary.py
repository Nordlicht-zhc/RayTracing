"""Summarize paired runs using per-layout medians, then equal-weight ratios."""
import csv
from collections import defaultdict
from statistics import median, geometric_mean
from pathlib import Path

folder = Path(__file__).parent
with (folder / "BVHLayoutSummary.csv").open("w", newline="") as output:
    writer = csv.writer(output)
    writer.writerow(["task", "objects", "scene", "seed", "pointer_build_ms", "linear_build_ms",
                     "pointer_task_ms", "linear_task_ms", "build_saved_pct", "task_saved_pct", "total_saved_pct"])
    for task, suffix, count in [("query", "Runs", 45), ("render", "Render", 8)]:
        groups = defaultdict(lambda: defaultdict(list))
        with (folder / f"BVHLayout{suffix}.csv").open() as f:
            for row in csv.DictReader(f):
                key = (row["objects"], row["scene"], row["seed"])
                b, t = float(row["build_ms"]), float(row[task + "_ms"])
                groups[key][row["layout"]].append((b, t, b + t))
        if len(groups) != count:
            raise ValueError("Incomplete benchmark")
        ratios = defaultdict(list)
        for key, runs in groups.items():
            if any(len(runs[k]) != 8 for k in ("pointer", "linear")):
                raise ValueError("Incomplete group")
            p, l = [list(map(median, zip(*runs[k]))) for k in ("pointer", "linear")]
            r = [x / y for x, y in zip(l, p)]
            writer.writerow([task, *key, *[round(x, 6) for x in (p[0], l[0], p[1], l[1])],
                             *[round(100 * (1 - v), 3) for v in r]])
            for group in (key[0], "all"):
                ratios[group].append(r)
        for group, values in ratios.items():
            print(task, group, "saved % (build, task, total)",
                  [round(100 * (1 - geometric_mean(col)), 2) for col in zip(*values)],
                  "task wins", sum(v[1] < 1 for v in values), "/", len(values))
