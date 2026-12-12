#!/usr/bin/env python3
"""Сводка попеременных кругов win_rounds.ps1: каталог win-raw с файлами «круг-сцена-потоки-движок.frames» (кадр,секунды).

Для каждой сцены и числа потоков: медиана, 99 % и наибольший кадр M и B (медиана по кругам), отношение M/B внутри круга —
среднее геометрическое и 95 % интервал Стьюдента по логарифмам, и сколько кругов из n M быстрее.
"""
import math, pathlib, statistics, sys
from collections import defaultdict

BASE = sys.argv[2] if len(sys.argv) > 2 else "B"  # с чем сравнивать M: B — Box3D, O — прежняя сборка M
T975 = {2: 12.706, 3: 4.303, 4: 3.182, 5: 2.776, 6: 2.571, 7: 2.447, 8: 2.365, 9: 2.306, 10: 2.262}


def frame_stats(path):
    times = sorted(float(line.split(",")[1]) for line in path.read_text().split() if "," in line)
    pick = lambda q: times[min(len(times) - 1, int(q * len(times)))]
    return {"med": pick(0.5), "p99": pick(0.99), "max": times[-1]}


def main(root):
    runs = defaultdict(dict)
    for path in pathlib.Path(root).glob("*.frames"):
        r, scene, threads, engine = path.stem.split("-")
        runs[(scene, int(threads))][(int(r), engine)] = frame_stats(path)
    print("сцена     потоки  M мед  B мед  M p99  B p99  M макс B макс | M/B мед [95 %]        M быстрее")
    for (scene, threads), cell in sorted(runs.items()):
        rounds = sorted({r for r, _ in cell if (r, "M") in cell and (r, BASE) in cell})
        if not rounds: continue
        get = lambda e, k: statistics.median(cell[(r, BASE if e == "B" else e)][k] for r in rounds)
        logs = [math.log(cell[(r, "M")]["med"] / cell[(r, BASE)]["med"]) for r in rounds]
        n, mean = len(logs), statistics.mean(logs)
        half = T975.get(n - 1, 2.0) * statistics.stdev(logs) / math.sqrt(n) if n > 1 else float("nan")
        faster = sum(x < 0 for x in logs)
        print(f"{scene:9} {threads:6} {get('M','med'):6.2f} {get('B','med'):6.2f} {get('M','p99'):6.2f} {get('B','p99'):6.2f} "
              f"{get('M','max'):6.2f} {get('B','max'):6.2f} | {math.exp(mean):5.2f} [{math.exp(mean-half):4.2f}…{math.exp(mean+half):4.2f}]"
              f"  {faster}/{n}")


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else "win-raw")
