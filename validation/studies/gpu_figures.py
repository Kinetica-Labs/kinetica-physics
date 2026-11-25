#!/usr/bin/env python3
"""Рисунки отчёта docs/reports/gpu-m2-2026-11-25.md: массовый режим M2 — кубы целиком на видеокарте.

Числа — замеры прибора gpu-cubes на свободной машине (RTX 3050, 2026-11-25); откуда каждое, сказано у константы. Запуск
без ключей переписывает docs/reports/figures/gpu-m2-*.svg; --png кладёт рядом png. Оформление — status_figures.py; цвета
стадий проверены validate_palette.js на подложке отчёта (у жёлтого и бирюзового контраст ниже 3:1 — у них подписи).
"""
import sys
from pathlib import Path

from matplotlib.patches import Patch

sys.path.insert(0, str(Path(__file__).resolve().parent))
from status_figures import BETTER, GRID, INK, MUTED, SURFACE, WAS, WORSE, frame, plt, ru, save

AQUA, YELLOW = "#1baf7a", "#eda100"  # слоты 3 и 4 категориальной палитры
STAGE_NAMES = ["поиск пар", "точки контакта", "раскраска", "решатель"]
STAGE_COLORS = [BETTER, WORSE, AQUA, YELLOW]
# Стадии кадра, мс: дождь из 100 000 кубов, 8 подшагов, 60 Гц, KP_STAGES=1, кадр 240 (среднее). Шаги — коммиты M2 по порядку.
# Последняя строка — наименьшее из трёх прогонов, когда карту стенда на 50–98 % занимали другие программы (DaVinci Resolve,
# Codex); на свободной карте решатель этого шага — 24,9 мс.
STEPS = [("пары по шарам", [0.92, 73.42, 1.71, 108.88]), ("пары по брускам", [0.67, 14.00, 1.45, 45.58]),
         ("тело одной записью", [0.71, 13.69, 1.27, 38.47]), ("жадная раскраска", [0.70, 13.34, 1.38, 36.75]),
         ("пары подряд по цветам", [0.75, 13.55, 1.83, 27.70])]
# Пирамида Box3D (BENCH, ребро 40 см, 4 подшага, 30 Гц), мс на кадр, среднее 60 кадров. Box3D — один поток на ядре.
PYRAMID = [(1015, 4.93, 9.78), (9455, 78.96, 23.11), (73810, 731.64, 216.51)]
# Наибольшее перекрытие за кадры 180–240, мм: (сцена, без тёплого старта между кадрами, с ним). Дождь, 4 подшага, 30 Гц.
OVERLAP = [("колонка из 10 кубов", 5.19, 1.09), ("400 кубов в 4 слоя", 26.82, 2.09), ("1 000 кубов в 10 слоёв", 58.05, 20.45)]


def stages():
    fig, ax = plt.subplots(figsize=(8.4, 3.8))
    for y, (name, values) in enumerate(reversed(STEPS)):
        left = 0.0
        for value, color in zip(values, STAGE_COLORS):
            ax.barh(y, value, left=left, height=0.56, color=color, edgecolor=SURFACE, linewidth=2)
            if value >= 6:
                ax.text(left + value / 2, y, ru(value, 0), ha="center", va="center", color=SURFACE if color == BETTER or color == WORSE else INK, fontsize=8)
            left += value
        ax.text(left + 2, y, f"{ru(left, 1)} мс", va="center", color=INK, fontsize=9, fontweight="bold")
    ax.set_yticks(range(len(STEPS))), ax.set_yticklabels([name for name, _ in reversed(STEPS)])
    ax.set_xlim(0, 215), ax.set_xlabel("мс на кадр: дождь из 100 000 кубов, 8 подшагов")
    ax.legend(handles=[Patch(color=color, label=name) for name, color in zip(STAGE_NAMES, STAGE_COLORS)], frameon=False, loc="upper center",
              bbox_to_anchor=(0.5, -0.3), ncol=4, fontsize=8)
    ax.set_title("Кадр по стадиям после каждого шага M2 (поиск пар и раскраска — меньше 2 мс)")
    frame(ax), save(fig, "gpu-m2-stages")


def versus():
    fig, ax = plt.subplots(figsize=(8.4, 3.6))
    cubes = [row[0] for row in PYRAMID]
    for column, name, color in ((1, "Box3D, один поток", WORSE), (2, "наша карта, весь кадр", BETTER)):
        values = [row[column] for row in PYRAMID]
        ax.plot(cubes, values, "-", color=color, linewidth=2, zorder=2)
        ax.plot(cubes, values, "o", color=color, markersize=8, markeredgecolor=SURFACE, markeredgewidth=2, zorder=3, label=name)
        for row in PYRAMID:
            higher = row[column] >= row[3 - column]  # подпись большего значения — над точкой, меньшего — под ней
            ax.annotate(f"{ru(row[column], 1)} мс", (row[0], row[column]), xytext=(8, 6 if higher else -13), textcoords="offset points", color=MUTED,
                        fontsize=8)
    ax.set_xscale("log"), ax.set_yscale("log"), ax.set_xlim(700, 150000), ax.set_ylim(2, 2000)
    ax.set_xticks(cubes), ax.set_xticklabels([ru(c, 0) for c in cubes])
    ax.set_xlabel("кубов в пирамиде (шкала логарифмическая)"), ax.set_ylabel("мс на кадр")
    ax.legend(frameon=False, loc="upper left", fontsize=8)
    ax.grid(axis="y", color=GRID, linewidth=0.8)
    ax.set_title("Пирамида Box3D: 4 подшага, 30 Гц — его настройки по умолчанию")
    frame(ax), save(fig, "gpu-m2-box3d")


def overlap():
    fig, ax = plt.subplots(figsize=(8.4, 2.6))
    for y, (name, was, now) in enumerate(OVERLAP):
        ax.plot([was, now], [y, y], color=GRID, linewidth=3, solid_capstyle="round", zorder=1)
        ax.plot(was, y, "o", color=WAS, markersize=8, markeredgecolor=SURFACE, markeredgewidth=2)
        ax.plot(now, y, "o", color=BETTER, markersize=8, markeredgecolor=SURFACE, markeredgewidth=2)
        ax.annotate(f"{ru(was, 1)} → {ru(now, 1)} мм", (was, y), xytext=(10, 0), textcoords="offset points", va="center", color=MUTED, fontsize=8)
    ax.set_yticks(range(len(OVERLAP))), ax.set_yticklabels([name for name, *_ in OVERLAP])
    ax.set_xlim(0, 75), ax.set_ylim(-0.6, len(OVERLAP) - 0.4), ax.set_xlabel("наибольшее перекрытие, мм")
    ax.plot([], [], "o", color=WAS, label="без тёплого старта между кадрами"), ax.plot([], [], "o", color=BETTER, label="с ним")
    ax.legend(frameon=False, loc="lower right", fontsize=8)
    ax.set_title("Тёплый старт между кадрами: стопки перестают проседать")
    frame(ax), save(fig, "gpu-m2-overlap")


if __name__ == "__main__":
    stages(), versus(), overlap()
