"""Сводит разность CPU во времени GJK и во всём том же профилированном шаге."""
import argparse
import csv
from pathlib import Path

from box3d_atom_results import ENGINES, ROUNDS, SCENES, bounds


def read(folder, name):
    with (folder/f"callsite-{name}.csv").open() as f:
        return list(csv.DictReader(f))


def number(v, digits):
    return f"{v:.{digits}f}".replace(".", ",")


def interval(values, digits=3):
    centre, lo, hi = bounds(values)
    return f"{number(centre, digits)} [{number(lo, digits)}; {number(hi, digits)}]"


def index(data, tag=None):
    return {(r["scene"], r["tape"], int(r["round"]), r["engine"]): r for r in data
            if tag is None or r["tag"] == tag}


def differences(scene, source, full, search, swept):
    rows = []
    for r in ROUNDS:
        k, b = [(scene, source, r, e) for e in ENGINES]
        cpu = float(full[k]["cpu_ms_frame"]) - float(full[b]["cpu_ms_frame"])
        discrete = float(search[k]["cpu_ms_frame"]) - float(search[b]["cpu_ms_frame"])
        ccd = float(swept[k]["cpu_ms_frame"]) - float(swept[b]["cpu_ms_frame"])
        rows.append((cpu, discrete, ccd, discrete + ccd))
    values = list(zip(*rows))
    for v in values:
        yield interval(v)
    lo = bounds(values[0])[1]
    yield interval([100*row[3]/row[0] for row in rows], 2) + "%" if lo > 0 and all(row[0]>0 for row in rows) else "—"


def report(folder):
    quality = read(folder, "integrity")
    sample = read(folder, "samples")
    full, search, swept = index(quality), index(sample, "gjk_discrete"), index(sample, "gjk_ccd")
    lines = ["## Вызовы GJK в поиске контактов и в CCD", "",
             "Каждая ячейка — среднее пяти пар и 95%-интервал Стьюдента на CPU1. Разности K − B в мс процессорного времени за кадр. Для суммы категорий сначала сложены разности внутри каждого круга. Процент дан при положительной разности всего шага во всех кругах и положительной нижней границе интервала.", "",
             "| Сцена / лента | Весь шаг | Дискретный GJK | GJK в CCD | Весь GJK | Доля проигрыша |",
             "|---|---:|---:|---:|---:|---:|"]
    for scene in SCENES:
        for tape in ENGINES:
            parts = [f"{scene} / {'K' if tape=='ours' else 'B'}", *differences(scene, tape, full, search, swept)]
            lines.append("| " + " | ".join(parts) + " |")
    lines.extend(["", "| Движок | Размечены как поиск/CCD | Все выборки в именованных функциях GJK | Доля |",
                  "|---|---:|---:|---:|"])
    for engine in ENGINES:
        data = [r for r in quality if r["engine"] == engine]
        known = sum(int(r["named_gjk_discrete_or_ccd"]) for r in data)
        total = sum(int(r["named_gjk_samples"]) for r in data)
        lines.append(f"| {engine} | {known} | {total} | {number(100*known/total,3)}% |")
    return "\n".join(lines) + "\n"


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    args.output.write_text(report(args.folder))
