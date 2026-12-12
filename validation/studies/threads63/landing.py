"""Разделение rain1000 по первому пересечению с полом в независимом проходе verify."""
import csv
from pathlib import Path
from statistics import median

from measure import THREADS
from summary import interval, load_runs, write_csv


def first_hit(path):
    with Path(path).open() as f:
        rows = list(csv.DictReader(f))
    assert [int(row['frame']) for row in rows] == list(range(121))
    assert all(int(row['asleep']) == 0 for row in rows)
    return next(int(row['frame']) for row in rows if float(row['floor_mm']) > 0)


def parts(runs, start, end):
    medians = {}
    for n in THREADS:
        for engine in ('M0', 'M', 'B'):
            group = runs.get(('rain1000', n, engine), {})
            if not group:
                continue
            center, tail, worst = {}, [], []
            for cycle, run in group.items():
                with (Path(run['path'])/'log').open() as f:
                    records = csv.DictReader(s for s in f if s.startswith('frame,') or s[0].isdigit())
                    times = sorted(float(r['step_us'])/1000 for r in records if start <= int(r['frame']) <= end)
                count = end-start+1
                assert len(times) == count
                center[cycle] = times[count//2]
                tail.append(times[99*count//100])
                worst.append(times[-1])
            if n == 1:
                medians[engine] = center
            base = medians.get(engine, {})
            shared = sorted(center.keys() & base.keys())
            if not shared:
                continue
            speed = median(base[k] for k in shared)/median(center[k] for k in shared)
            ratios = [base[k]/center[k] for k in shared]
            yield (start, end, n, engine, len(group), median(center.values()), median(tail), max(worst),
                   len(shared), speed, speed/n, *interval(ratios))


hit = first_hit('raw/base/rain1000.csv')
assert hit == first_hit('raw/full/Btime-rain1000.csv')
data = load_runs()
header = 'first last n engine rounds median_ms p99_ms max_ms paired speed efficiency paired_speed lo95 hi95'
write_csv('landing.csv', header, [*parts(data, 1, hit-1), *parts(data, hit, 120)])
print(f'rain1000, первое пересечение с полом на кадре {hit}')
