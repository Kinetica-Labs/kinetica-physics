"""Разбор повтора замера codex-tall: строки «T круг column400 base|final load | кадр, мс: медиана …» из вывода tall-rounds.ps1.
Отношение final/base внутри пары, среднее и 95 % Стьюдента — для первых 5 пар (как у автора) и для всех.

  tall_stats.py вывод.txt
"""
import math
import re
import sys

T975 = {1: 12.706, 2: 4.303, 3: 3.182, 4: 2.776, 5: 2.571, 6: 2.447, 7: 2.365, 8: 2.306, 9: 2.262, 10: 2.228}
runs = {}
for line in open(sys.argv[1], encoding='utf-8', errors='replace'):
    m = re.match(r'T (\d+) (\S+) (\S+) (\S+) \| .*медиана ([\d.]+), 95 % ([\d.]+), 99 % ([\d.]+), наибольший ([\d.]+), среднее ([\d.]+)', line.strip())
    if m:
        runs.setdefault(int(m.group(1)), {})[m.group(3)] = {'load': m.group(4), 'median': float(m.group(5)), 'p99': float(m.group(7)), 'max': float(m.group(8)), 'mean': float(m.group(9))}


def interval(values):
    n = len(values)
    mean = sum(values) / n
    sd = math.sqrt(sum((v - mean) ** 2 for v in values) / (n - 1))
    half = T975[n - 1] * sd / math.sqrt(n)
    return mean, mean - half, mean + half


pairs = [r for r in sorted(runs) if 'base' in runs[r] and 'final' in runs[r]]
print('пар:', len(pairs), '; занятых запусков:', sum(v['load'].startswith('busy') for r in pairs for v in runs[r].values()))
for r in pairs:
    b, f = runs[r]['base'], runs[r]['final']
    print(f"  пара {r:2d}: base {b['median']:.3f} / {b['p99']:.3f} / {b['max']:.3f}   final {f['median']:.3f} / {f['p99']:.3f} / {f['max']:.3f}   ({b['load']}, {f['load']})")
for name, chosen in (('первые 5 пар', pairs[:5]), ('все пары', pairs)):
    if len(chosen) < 2:
        continue
    print(name + f' (n = {len(chosen)}):')
    for metric, label in (('median', 'медиана'), ('p99', '99 %'), ('max', 'наибольший'), ('mean', 'среднее')):
        base = sum(runs[r]['base'][metric] for r in chosen) / len(chosen)
        final = sum(runs[r]['final'][metric] for r in chosen) / len(chosen)
        mean, lo, hi = interval([runs[r]['final'][metric] / runs[r]['base'][metric] for r in chosen])
        print(f'  {label:11s} base {base:7.3f} мс → final {final:7.3f} мс; отношение {mean:.4f} [{lo:.4f}; {hi:.4f}]')
