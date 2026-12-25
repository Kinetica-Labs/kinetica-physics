#!/usr/bin/env python3
"""Таблицы экзамена трудных сцен из строк compare-hard и hard-box3d; что за прогон — видно по полям строки.

    python3 validation/engines/hard_table.py строки.jsonl …

Пределы (limits): клетка — запас до точного предела, с которого постройка стоит и при всех больших запасах; единица — точный ответ.
Симметрии (symmetry): расхождение сцены и её образа, мм; «!» — образ рухнул, а сама сцена устояла. Геном (genome): буквы стыков в конце
прогона и первый стык, который изменился, — с него начинается обвал.
"""
import json
import sys
from collections import defaultdict


def limit_cell(runs):
    """Прогоны одной сцены с разными запасами: сверху вниз до первого обвала."""
    holds = None
    for share in sorted(runs, reverse=True):
        if not runs[share]["stands"]:
            break
        holds = share
    if holds is None:
        return "не стоит и при ×2"
    steady = runs.get(1.5)
    return f"{holds:.4g}" + (f"; {steady['ms']:.2g} мс, худший {steady['worst_ms']:.2g}" if steady else "")


def symmetry_cell(runs):
    run = runs[None]
    fell = run["image_moved_mm"] > run["limit_mm"] >= run["moved_mm"]
    return f"{run['gap_mm']:.2g}" + ("!" if fell else "")


def genome_cell(runs):
    parts = []
    for share, run in sorted(runs.items()):
        first = f", первым {run['seams'][run['changes'][0][1]]} на кадре {run['changes'][0][0]}" if run["changes"] else ""
        parts.append(f"×{share:g}: `{run['letters']}`{first}")
    return "; ".join(parts)


KINDS = {"limits": limit_cell, "symmetry": symmetry_cell, "genome": genome_cell}


def table(kind, rows):
    cells, engines = defaultdict(lambda: defaultdict(dict)), []
    for row in rows:
        name = row["scene"] + (f", {row['symmetry']}" if kind == "symmetry" else "")
        cells[name][row["engine"]][row.get("share")] = row
        if row["engine"] not in engines:
            engines.append(row["engine"])
    print("| сцена | " + " | ".join(engines) + " |\n|" + "---|" * (len(engines) + 1))
    for name, by_engine in cells.items():
        print(f"| {name} | " + " | ".join(KINDS[kind](by_engine[engine]) if engine in by_engine else "—" for engine in engines) + " |")
    print()


def main(paths):
    rows = defaultdict(list)
    for path in paths:
        with open(path, encoding="utf-8") as lines:
            for row in map(json.loads, lines):
                rows["symmetry" if "symmetry" in row else "genome" if "letters" in row else "limits"].append(row)
    for kind, found in rows.items():
        table(kind, found)


if __name__ == "__main__":
    main(sys.argv[1:])
