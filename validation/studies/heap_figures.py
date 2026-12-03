#!/usr/bin/env python3
"""Рисунок отчёта docs/reports/cpu-heap-2026-12-04.md: кадр кучи на процессоре по стадиям шага рядом с кадром Box3D.

Числа — docs/reports/data/cpu-heap-2026-12-04.jsonl (study-frame-covariance rain, study-frame-stages pyramid3d, compare-box3d;
стенд, один поток). Запуск без ключей переписывает docs/reports/figures/cpu-heap-stages.svg. Оформление — status_figures.py.
"""
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from status_figures import BETTER, GRID, INK, MUTED, SURFACE, WAS, WORSE, plt, ru, save

DATA = Path(__file__).resolve().parents[2] / "docs/reports/data/cpu-heap-2026-12-04.jsonl"
STAGES = (("нормали", INK), ("сдвиг", BETTER), ("тёплый старт", "#7fb0e6"), ("трение", WAS), ("пары", "#c9c8c3"), ("контакты", "#e4e3df"))
BARS = (("до правки", "дождь 2 000 кубов\nдо правки"), ("разложение островка живёт между подшагами", "дождь 2 000 кубов\nпосле правки"),
        ("пирамида из 1 015 кубов (остров на пружинах)", "пирамида из 1 015 кубов"))
RIVAL = (3.41, 3.41, 6.26)  # кадр Box3D на той же сцене, мс (строка heap_rival)


def stages():
    """Кадр по стадиям: три полосы и отметка всего кадра Box3D на каждой."""
    measured = {r["build"]: r for r in map(json.loads, DATA.read_text(encoding="utf-8").splitlines()) if r["kind"] == "heap_stages"}
    fig, ax = plt.subplots(figsize=(9.6, 3.6))
    for y, ((build, label), rival) in enumerate(zip(BARS[::-1], RIVAL[::-1])):
        row, left = measured[build], 0.0
        for name, color in STAGES:
            ax.barh(y, row["ms"][name], left=left, height=0.56, color=color, edgecolor=SURFACE, linewidth=2, label=name if y == 2 else None)
            if row["ms"][name] > 4:
                ax.text(left + row["ms"][name] / 2, y, ru(row["ms"][name], 1), ha="center", va="center", fontsize=8, color=SURFACE if color in (INK, BETTER) else INK)
            left += row["ms"][name]
        ax.barh(y, row["frame_ms"] - left, left=left, height=0.56, color=SURFACE, edgecolor=GRID, linewidth=1, label="остальное" if y == 2 else None)
        ax.text(row["frame_ms"] + 0.8, y, f"{ru(row['frame_ms'], 1)} мс", va="center", fontsize=9, color=INK, fontweight="bold")
        ax.plot([rival, rival], [y - 0.4, y + 0.4], color=WORSE, linewidth=2.5)
        ax.text(rival + 0.6, y + 0.36, f"Box3D: {ru(rival, 1)} мс", va="bottom", fontsize=8, color=INK)
    ax.set_yticks(range(3)), ax.set_yticklabels([label for _, label in BARS[::-1]], fontsize=9), ax.set_xlim(0, 68), ax.set_ylim(-0.5, 2.75)
    ax.set_xlabel("время кадра, мс (один поток)", fontsize=8), ax.grid(axis="x", color=GRID, linewidth=0.6), ax.set_axisbelow(True), ax.tick_params(axis="y", length=0)
    for side in ("top", "right", "left"):
        ax.spines[side].set_visible(False)
    ax.legend(fontsize=7, frameon=False, ncol=7, loc="upper left", bbox_to_anchor=(0, 1.14))
    fig.text(0.02, -0.04, "Дождь — кадры 20–180, когда все кубы уже стоят колоннами. Оранжевая черта — весь кадр Box3D на той же сцене.", fontsize=8, color=MUTED)
    fig.suptitle("Куча на процессоре: куда уходит кадр", x=0.02, y=1.08, ha="left", fontweight="bold")
    save(fig, "cpu-heap-stages")


if __name__ == "__main__":
    stages()
