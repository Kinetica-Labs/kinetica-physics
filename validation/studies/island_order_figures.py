#!/usr/bin/env python3
"""Рисунок отчёта docs/reports/rigid-island-scaling-2026-12-04.md: цена разложения жёсткой задачи острова при разных порядках строк.

Числа — строки island_order в docs/reports/data/rigid-island-scaling-2026-12-04.jsonl: умножений на одно разложение Холецкого
самого крупного острова сцены. Запуск без ключей переписывает docs/reports/figures/island-order.svg. Оформление — status_figures.py.
"""
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from status_figures import BETTER, INK, MUTED, WAS, WORSE, frame, plt, ru, save

DATA = Path(__file__).resolve().parents[2] / "docs/reports/data/rigid-island-scaling-2026-12-04.jsonl"
NAMES = {"stack10": "стопка из 10", "column100": "столбик из 100", "standard-pyramid": "пирамида из 36",
         "standard-wall": "стена после удара шара", "pyramid55": "пирамида из 55", "standard-pile": "куча в ящике", "standard-bowl": "чаша со сложными телами",
         "pyramid3d5": "трёхмерная пирамида, 55 кубов", "pyramid3d8": "трёхмерная пирамида, 204 куба", "pyramid3d14": "трёхмерная пирамида, 1 015 кубов"}
# Мерка, подпись, цвет, знак: всё разложение без нулей — серым, нынешний порядок — чёрным, два порядка из чужого опыта — цветом.
MARKS = (("dense_work", "плотное", WAS, "|"), ("profile_natural", "профиль, порядок как сейчас", INK, "o"),
         ("profile_rcm", "профиль, обход графа (RCM)", BETTER, "D"), ("sparse_minimum_degree", "общее разреженное, наименьшая степень", WORSE, "s"))


def work(row, key):
    """Умножений; None — мерка для этого острова не считалась (наименьшая степень у самого крупного)."""
    return row[key] if key == "dense_work" else row[key][1] if key in row else None


def orders():
    """Точки на логарифмической оси: одно разложение острова, умножений; сцены — по числу строк."""
    rows = sorted((r for r in map(json.loads, DATA.read_text(encoding="utf-8").splitlines()) if r["kind"] == "island_order"), key=lambda r: -r["rows"])
    fig, ax = plt.subplots(figsize=(9.6, 0.42 * len(rows) + 1.4))
    for y, row in enumerate(rows):
        marks = [(mark, work(row, mark[0])) for mark in MARKS if work(row, mark[0]) is not None]
        values = [value for _, value in marks]
        ax.plot([min(values), max(values)], [y, y], color=WAS, linewidth=1, zorder=1)
        for (key, label, color, marker), value in marks:
            ax.scatter(value, y, s=70 if marker == "|" else 46, color=color, marker=marker, zorder=3, edgecolor="white" if marker != "|" else color,
                       linewidth=1, label=label if row is rows[-1] else None)  # у самого малого острова есть все четыре мерки
        gain = work(row, "profile_natural") / work(row, "profile_rcm")
        ax.text(max(values) * 1.5, y, f"обход графа: ×{ru(gain, 2 if gain < 10 else 0)}", va="center", fontsize=8, color=MUTED)
    ax.set_yticks(range(len(rows)))
    ax.set_yticklabels([f"{NAMES.get(r['scene'], r['scene'])}, строк: {ru(r['rows'], 0)}" for r in rows], fontsize=9)
    ax.set_xscale("log"), ax.set_xlim(left=min(work(r, "profile_rcm") for r in rows) / 6, right=max(r["dense_work"] for r in rows) * 60)
    ax.set_xlabel("умножений на одно разложение самого крупного острова сцены (логарифмическая ось)", fontsize=8)
    frame(ax), ax.set_ylim(-0.7, len(rows) - 0.3)
    ax.legend(fontsize=7, frameon=False, ncol=4, loc="lower left", bbox_to_anchor=(0, 1.0))
    fig.suptitle("Сколько стоит разложение острова при разном порядке строк", x=0.02, y=1.0, ha="left", fontweight="bold")
    save(fig, "island-order")


if __name__ == "__main__":
    orders()
