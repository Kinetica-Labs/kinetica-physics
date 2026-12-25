#!/usr/bin/env python3
"""Рисунок отчёта docs/reports/world-contacts-2026-12-10.md: из чего состоит один ближний поиск пары частей (examinePairWithin)
в куче из 64 составных тел — такты на пару по стадиям, кадр 50.

Числа — строки docs/reports/data/near-search-2026-12-10.jsonl (прибор build/remote/toy-near.cpp вне git, стенд). Запуск без ключей
переписывает docs/reports/figures/near-search-split.svg; --png кладёт рядом png. Оформление и цвета — status_figures.py.
"""
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from status_figures import BETTER, MUTED, WORSE, frame, plt, ru, save

DATA = Path(__file__).resolve().parents[2] / "docs/reports/data/near-search-2026-12-10.jsonl"
SCENES = [("heapb-64", "оболочки до 40 вершин (heapb-64)", BETTER), ("heap-64", "обычные оболочки (heap-64)", WORSE)]


def main():
    rows = {r["scene"]: r for r in map(json.loads, DATA.read_text(encoding="utf-8").splitlines()) if r["frame"] == 50}
    stages = sorted(rows["heap-64"]["ticks"], key=lambda s: -sum(rows[name]["ticks"][s] for name, _, _ in SCENES))
    fig, ax = plt.subplots(figsize=(7.2, 3.4))
    height = 0.38
    for k, (name, label, colour) in enumerate(SCENES):
        row = rows[name]
        ys = [i + (k - 0.5) * (height + 0.04) for i in range(len(stages))]
        ax.barh(ys, [row["ticks"][s] / 1000 for s in stages], height=height, color=colour, label=f"{label}: {ru(row['total'] / 1000)} тыс. на пару")
        edges = row["ticks"]["рёбра"]
        ax.text(edges / 1000 + 0.3, ys[0], f"{ru(100 * edges / row['total'], 0)} % поиска", va="center", fontsize=8, color=MUTED)
    ax.set_yticks(range(len(stages)), stages)
    ax.invert_yaxis()
    ax.set_xlabel("тысяч тактов на пару частей (2,6 ГГц)")
    ax.legend(loc="lower right", frameon=False)
    frame(ax)
    ax.set_title("Ближний поиск пары: больше всего стоит перебор пар рёбер")
    save(fig, "near-search-split")


if __name__ == "__main__":
    main()
