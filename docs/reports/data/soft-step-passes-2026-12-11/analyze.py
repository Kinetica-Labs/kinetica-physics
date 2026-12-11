"""Разбор попеременных кругов (rounds.ps1): отношение времени кадра двух программ внутри круга, среднее и 95 % интервал Стьюдента.

  analyze.py вывод.txt [пары]      пары — «X/Y,Z/Y…»; без них — каждая программа против H и против B
Строка прогона: R круг сцена программа load | кадр, мс: медиана …, 95 % …, 99 % …, наибольший …, среднее … | {след последнего кадра}
Знак после интервала: «−» — интервал целиком ниже 1 (быстрее), «+» — целиком выше (медленнее), «=» — накрывает 1.
"""
import math
import re
import sys
from collections import defaultdict

T975 = {1: 12.706, 2: 4.303, 3: 3.182, 4: 2.776, 5: 2.571, 6: 2.447, 7: 2.365, 8: 2.306, 9: 2.262, 10: 2.228, 11: 2.201}
SCENES = ['stack-pyr140', 'stack-pyr285', 'stack-pyr385', 'stack-pyr385-j', 'stack-towers200', 'stack-towers200-j', 'column100',
          'column400', 'column400-j', 'editor-scene', 'editor-bounded', 'heap-8', 'heap-27', 'heap-64', 'heapb-27', 'heapb-64']


def parse(path):
    runs = defaultdict(dict)  # (scene, round) -> kind -> dict
    for line in open(path, encoding='utf-8', errors='replace'):
        m = re.match(r'R (\d+) (\S+) (\S+) (\S+) \| (.*?) \| (.*)$', line.strip())
        if not m:
            continue
        rnd, scene, kind, load, timing, trace = int(m.group(1)), m.group(2), m.group(3), m.group(4), m.group(5), m.group(6)
        t = re.search(r'медиана ([\d.]+), 95 % ([\d.]+), 99 % ([\d.]+), наибольший ([\d.]+), среднее ([\d.]+)', timing)
        if not t:
            print('нет времени:', line.strip()[:120], file=sys.stderr)
            continue
        runs[(scene, rnd)][kind] = {'median': float(t.group(1)), 'p99': float(t.group(3)), 'max': float(t.group(4)), 'load': load, 'trace': trace}
    return runs


def interval(values):
    n = len(values)
    mean = sum(values) / n
    if n < 2:
        return mean, float('nan'), float('nan')
    sd = math.sqrt(sum((v - mean) ** 2 for v in values) / (n - 1))
    half = T975[n - 1] * sd / math.sqrt(n)
    return mean, mean - half, mean + half


def table(runs, scenes, top, bottom):
    print(f'\n{top} / {bottom}: среднее отношение [95 % Стьюдента]; время — медиана по кругам, мс')
    print(f'{"сцена":20s} {"n":>2s} | {"медиана":^24s} | {"99 %":^24s} | {"наибольший":^24s} | {top:>5s} мед/99/наиб | {bottom:>5s} мед/99/наиб')
    geo, marks = [], defaultdict(list)
    for scene in scenes:
        rounds = sorted(r for (s, r) in runs if s == scene and top in runs[(s, r)] and bottom in runs[(s, r)])
        if not rounds:
            continue
        cells = []
        for metric in ('median', 'p99', 'max'):
            ratios = [runs[(scene, r)][top][metric] / runs[(scene, r)][bottom][metric] for r in rounds]
            mean, lo, hi = interval(ratios)
            mark = ' ' if not (lo == lo) else ('-' if hi < 1 else '+' if lo > 1 else '=')
            cells.append(f'{mean:6.3f} [{lo:5.3f}; {hi:5.3f}] {mark}')
            marks[metric].append(mark)
            if metric == 'median':
                geo.append(mean)
        mid = lambda kind, metric: sorted(runs[(scene, r)][kind][metric] for r in rounds)[len(rounds) // 2]
        print(f'{scene:20s} {len(rounds):2d} | ' + ' | '.join(cells) + f' | {mid(top, "median"):6.2f} {mid(top, "p99"):6.2f} {mid(top, "max"):6.2f} | '
              f'{mid(bottom, "median"):6.2f} {mid(bottom, "p99"):6.2f} {mid(bottom, "max"):6.2f}')
    if geo:
        count = lambda metric: ' '.join(f'{sign}{marks[metric].count(sign)}' for sign in '-=+')
        print(f'среднее геометрическое отношения медиан: {math.exp(sum(math.log(g) for g in geo) / len(geo)):.3f};  медиана: {count("median")};  99 %: {count("p99")};  наибольший: {count("max")}')


def main():
    runs = parse(sys.argv[1])
    scenes = [s for s in SCENES if any(k[0] == s for k in runs)] + sorted({k[0] for k in runs} - set(SCENES))
    kinds = sorted({kind for v in runs.values() for kind in v})
    busy = sum(1 for v in runs.values() for r in v.values() if r['load'].startswith('busy'))
    print(f'прогонов {sum(len(v) for v in runs.values())}, программы {kinds}, запусков при занятом ядре: {busy}')
    if len(sys.argv) > 2:
        pairs = [tuple(p.split('/')) for p in sys.argv[2].split(',')]
    else:
        pairs = [(k, other) for other in ('H', 'B') if other in kinds for k in kinds if k not in ('H', 'B')]
    for top, bottom in pairs:
        table(runs, scenes, top, bottom)
    if 'H' in kinds:
        for kind in [k for k in kinds if k not in ('H', 'B')]:
            both = [(key, v) for key, v in sorted(runs.items()) if kind in v and 'H' in v]
            differ = [key for key, v in both if v[kind]['trace'] != v['H']['trace']]
            print(f'след последнего кадра у {kind} и H: совпал в {len(both) - len(differ)} парах прогонов, разошёлся в {len(differ)}' + (f': {differ[:8]}' if differ else ''))


main()
