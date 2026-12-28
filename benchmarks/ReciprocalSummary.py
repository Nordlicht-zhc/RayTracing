"""Median times per workload, equal weight across workloads."""
import csv
import sys
from collections import defaultdict
from pathlib import Path
from statistics import geometric_mean, median

folder = Path(__file__).parent
suffix = sys.argv[1] if len(sys.argv) > 1 else ''
runs = defaultdict(lambda: defaultdict(dict))
with (folder / f'Reciprocal{suffix}Runs.csv').open() as f:
    for row in csv.DictReader(f):
        key = tuple(row[k] for k in ('task', 'method', 'objects', 'scene', 'seed'))
        t = float(row['task_ms'])
        runs[key][row['version']][int(row['round'])] = (t, t + float(row['build_ms']))
if len(runs) != 48:
    raise ValueError('Incomplete benchmark')

groups = defaultdict(list)
for (task, method, n, scene, seed), versions in runs.items():
    if set(versions) != {'direct', 'inverse'} or any(
            set(v) != set(range(1, 7)) for v in versions.values()):
        raise ValueError('Missing paired runs')
    a, b = [list(map(median, zip(*versions[k].values()))) for k in ('direct', 'inverse')]
    for name in ([scene, 'all'] if method == 'hybrid' else [scene]):
        groups[task, method, n, name].append((a[0], b[0], b[0]/a[0], b[1]/a[1]))

with (folder / f'Reciprocal{suffix}Summary.csv').open('w', newline='') as f:
    writer = csv.writer(f)
    writer.writerow(['task', 'method', 'objects', 'scene', 'groups', 'direct_ms', 'inverse_ms',
                     'task_saved_pct', 'total_saved_pct', 'wins'])
    for key, values in sorted(groups.items()):
        a, b, t, total = map(geometric_mean, zip(*values))
        writer.writerow([*key, len(values), round(a, 4), round(b, 4), round(100*(1-t), 3),
                         round(100*(1-total), 3), sum(v[2] < 1 for v in values)])
