"""Проверка пар M/B и таблица для отчёта. Данные берутся только из завершённых запусков."""
from pathlib import Path
import json
import statistics as stats
import sys

from measure import ROOT, SCENES, THREADS, settings
from summary import interval, load_runs, plan, write_csv


def verify_run(row):
    scene, n, cycle, engine = row['key']
    path = Path(row['path'])
    assert path.parent == ROOT / scene / str(n) / str(cycle) / engine
    args, env, frames = settings(scene, engine, n, path)
    assert row['argv'] == args and row['env'] == env and row['frames'] == frames
    assert row['end'] > row['start'] and row['cpu_s'] > 0 and row['wall_s'] > 0
    assert 12 != n or not row['checking']
    assert not row['resumed']
    return row['start'], row['end']


def by_engine(records):
    values = list(records.values())
    cpu = stats.median(r['cpu_s']/r['wall_s'] for r in values)
    return (stats.median(r['p50'] for r in values), stats.median(r['p99'] for r in values),
            max(r['maximum'] for r in values), cpu, 100*cpu/24)


def pair(left, right):
    assert set(left) == set(right) == {1, 2, 3, 4, 5}
    ratios, clean = [], []
    for i in sorted(left):
        a, b = left[i], right[i]
        if i % 2:
            assert a['end'] <= b['start']
        else:
            assert b['end'] <= a['start']
        ratios.append(a['p50']/b['p50'])
        if max(a['sibling'], b['sibling']) <= 25:
            clean.append(ratios[-1])
    return (*interval(ratios), len(clean), stats.median(clean) if clean else '')


def results(runs):
    for scene in SCENES:
        for n in THREADS:
            if (scene, n, 'M') not in runs:
                continue
            m = runs[scene, n, 'M']
            b = runs[scene, n, 'B']
            time_m, time_b = by_engine(m), by_engine(b)
            speed_m = by_engine(runs[scene, 1, 'M'])[0]/time_m[0]
            speed_b = by_engine(runs[scene, 1, 'B'])[0]/time_b[0]
            yield (scene, n, *time_m, *time_b, time_m[0]/time_b[0], speed_m, speed_b, *pair(m, b))


def audit():
    rows = []
    for name in sys.argv[2:]:
        folder = Path('raw') / name
        assert (folder/'done').exists()
        count = 0
        for ok in folder.glob('*/*/*/*/ok'):
            path = ok.parent / ok.read_text().strip()
            run = json.loads((path/'run.json').read_text())
            assert Path(run['path']) == path and not run['resumed']
            assert max(run['background'][c+k] for c in run['cpus'] for k in (0, 12)) <= 25
            assert not run['checking'] or max(run['cpus']) < 10
            assert set(run['cpus']) <= set(range(12))
            assert len(set(run['cpus'])) == len(run['cpus']) == run['key'][1]
            assert run['key'][1] != 1 or run['cpus'] == [7]
            assert run['env']['KP_THREADS'] == str(run['key'][1])
            assert run['sibling'] == max(run['during'][c+12] for c in run['cpus'])
            assert run['start'] < run['end']
            rows.append((run['start'], run['end']))
            count += 1
        print(name, count)
    rows.sort()
    assert all(a[1]<=b[0] for a,b in zip(rows,rows[1:]))
    print('Проверено запусков',len(rows),'пересечений 0, стартов сверх порога 0')


def main():
    if sys.argv[1] == 'audit':
        return audit()
    assert (ROOT/'done').exists()
    runs = load_runs()
    times = sorted(verify_run(r) for group in runs.values() for r in group.values())
    assert len(times) == len(list(plan()))
    assert all(a[1]<=b[0] for a,b in zip(times,times[1:]))
    header = ('scene n m50 m99 mmax cpu_m cpu24_m b50 b99 bmax cpu_b cpu24_b '
              'ratio speed_m speed_b paired_ratio lo95 hi95 clean clean_median')
    write_csv('comparison.csv', header, results(runs))
    print('Сравнение проверено',len(times))


if __name__ == '__main__':
    main()
