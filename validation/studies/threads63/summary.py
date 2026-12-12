"""Итоги по завершённым кругам, только исходные строки выбранных запусков."""
import csv
import json
import math
import statistics as stats

from measure import CPUS, ROOT, SCENES, THREADS, repeat, sequence, values


def plan():
    return repeat() if (ROOT/'paired').exists() else sequence(False)


def load_runs():
    runs = {}
    for key in plan():
        path = ROOT.joinpath(*map(str, key))
        if not (path/'ok').exists():
            continue
        work = path / (path/'ok').read_text().strip()
        result = json.loads((work/'run.json').read_text())
        scene, n, cycle, engine = key
        assert tuple(result['key']) == key and not result['resumed']
        cpus = tuple(result['cpus'])
        assert len(set(cpus)) == len(cpus) == n and set(cpus) <= set(CPUS)
        free = [c for c in CPUS if max(result['background'][c],result['background'][c+12])<=25
                and (not result['checking'] or c<10)]
        assert cpus == CPUS[:n] or (n in (2,4,8) and cpus == tuple(free[:n]))
        assert not result['checking'] or max(cpus)<10
        assert max(result['background'][c+d] for c in result['cpus'] for d in (0, 12)) <= 25
        assert result['sibling'] == max(result['during'][c+12] for c in result['cpus'])
        size = result['frames']
        times = values(work, scene, engine, size)
        assert [result[k] for k in ('p50', 'p99', 'maximum')] == [times[size//2], times[99*size//100], times[-1]]
        runs.setdefault((scene, n, engine), {})[cycle] = result
    return runs


def interval(ratios):
    # 95% ДИ для геометрического среднего отношений в пяти парных кругах.
    logs = list(map(math.log, ratios))
    center = stats.mean(logs)
    if len(logs) != 5:
        return math.exp(center), '', ''
    radius = 2.776445105 * stats.stdev(logs) / math.sqrt(5)
    return math.exp(center), math.exp(center-radius), math.exp(center+radius)


def compare(runs, key, other):
    left, right = runs[key], runs[other]
    paired = [(left[i], right[i]) for i in sorted(left.keys() & right.keys())]
    clean = [(a, b) for a, b in paired if max(a['sibling'], b['sibling']) <= 25]
    if not paired:
        return
    for stat in ('p50', 'p99', 'maximum'):
        ratios = [a[stat]/b[stat] for a, b in paired]
        filtered = [a[stat]/b[stat] for a, b in clean]
        yield (*key, other[1], other[2], stat, len(ratios), *interval(ratios),
               sum(r < 1 for r in ratios), len(filtered), stats.median(filtered) if filtered else '')


def scaling(runs, key):
    scene, n, engine = key
    base = runs.get((scene, 1, engine), {})
    current = runs[key]
    cycles = sorted(base.keys() & current.keys())
    if not cycles:
        return
    first = stats.median(base[i]['p50'] for i in cycles)
    many = stats.median(current[i]['p50'] for i in cycles)
    speed = first / many
    serial = (n/speed-1)/(n-1) if n>1 else ''
    clean = [i for i in cycles if max(base[i]['sibling'],current[i]['sibling']) <= 25]
    ratios = [base[i]['p50']/current[i]['p50'] for i in cycles]
    filtered = [base[i]['p50']/current[i]['p50'] for i in clean]
    yield (*key,len(cycles),speed,speed/n,serial,*interval(ratios),
           len(clean),stats.median(filtered) if filtered else '')


def write_csv(name, header, rows):
    with (ROOT/name).open('w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(header.split())
        writer.writerows(rows)


def main():
    runs = load_runs()
    groups, ratios, speeds = [], [], []
    for scene in SCENES:
        for n in THREADS:
            for engine in ('M0', 'M', 'B'):
                key = scene, n, engine
                if key not in runs:
                    continue
                group = list(runs[key].values())
                middle = [stats.median(r[k] for r in group) for k in ('p50', 'p99', 'maximum')]
                groups.append((*key, len(group), sum(r['sibling'] <= 25 for r in group), *middle,
                               max(r['maximum'] for r in group), sum(r['frames'] for r in group),
                               stats.median(r['cpu_s']/r['wall_s'] for r in group)))
                if engine!='M0':
                    speeds.extend(scaling(runs, key))
                if engine!='M':
                    continue
                for base in ((scene, 1, 'M'), (scene, 1, 'M0'), (scene, n, 'B')):
                    if base != key and base in runs:
                        ratios.extend(compare(runs, key, base))
    write_csv('groups.csv', 'scene n engine rounds clean median_ms p99_ms median_max_ms max_ms frames cpu_per_wall', groups)
    write_csv('ratios.csv', 'scene n engine base_n base_engine metric rounds ratio lo95 hi95 faster clean clean_median', ratios)
    write_csv('scaling.csv', 'scene n engine rounds speed efficiency serial_effective paired_speed lo95 hi95 clean clean_median', speeds)
    total = sum(len(g) for g in runs.values())
    print(f'Запусков {total} из {len(list(plan()))}. Групп {len(groups)}.')
    if (ROOT/'done').exists():
        assert total == len(list(plan()))


if __name__ == '__main__':
    main()
