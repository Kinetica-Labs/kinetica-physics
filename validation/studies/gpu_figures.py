#!/usr/bin/env python3
"""Рисунки отчёта docs/reports/gpu-m2-2026-11-25.md: массовый режим M2 — кубы целиком на видеокарте.

Числа — замеры прибора gpu-cubes на свободной машине (RTX 3050, 2026-11-25); откуда каждое, сказано у константы. Запуск
без ключей переписывает docs/reports/figures/gpu-m2-*.svg; --png кладёт рядом png. Оформление — status_figures.py; цвета
стадий проверены validate_palette.js на подложке отчёта (у жёлтого и бирюзового контраст ниже 3:1 — у них подписи).
"""
import json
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
         ("пары подряд по цветам", [0.75, 13.55, 1.83, 27.70]), ("постоянная площадка", [0.74, 5.73, 1.86, 25.27])]
# Пирамида из 73 810 кубов (BENCH=60, 4 подшага, 30 Гц), стадии, мс на кадр, свободная карта: до шагов 1–2 и после.
PYRAMID_STEPS = [("до шагов 1–2", [1.01, 68.16, 22.79, 72.86]), ("постоянная площадка", [1.01, 48.41, 23.09, 67.96])]
# Пирамида Box3D (BENCH, ребро 40 см, 4 подшага, 30 Гц), мс на кадр, среднее 60 кадров: (кубов, Box3D одним потоком на
# ядре, карта в начале M2, карта после шагов 1–2 на свободной карте).
PYRAMID = [(1015, 4.93, 9.78, 4.91), (9455, 78.96, 23.11, 13.43), (73810, 731.64, 216.51, 140.48)]
# Наибольшее перекрытие за кадры 180–240, мм: (сцена, без тёплого старта между кадрами, с ним). Дождь, 4 подшага, 30 Гц.
OVERLAP = [("колонка из 10 кубов", 5.19, 1.09), ("400 кубов в 4 слоя", 26.82, 2.09), ("1 000 кубов в 10 слоёв", 58.05, 20.45)]


def stages(rows, name, title, limit, label):
    fig, ax = plt.subplots(figsize=(8.4, 1.2 + 0.55 * len(rows)))
    for y, (row, values) in enumerate(reversed(rows)):
        left = 0.0
        for value, color in zip(values, STAGE_COLORS):
            ax.barh(y, value, left=left, height=0.56, color=color, edgecolor=SURFACE, linewidth=2)
            if value >= 6:
                ax.text(left + value / 2, y, ru(value, 0), ha="center", va="center", color=SURFACE if color == BETTER or color == WORSE else INK, fontsize=8)
            left += value
        ax.text(left + limit / 100, y, f"{ru(left, 1)} мс", va="center", color=INK, fontsize=9, fontweight="bold")
    ax.set_yticks(range(len(rows))), ax.set_yticklabels([row for row, _ in reversed(rows)])
    ax.set_xlim(0, limit), ax.set_xlabel(label)
    ax.legend(handles=[Patch(color=color, label=name) for name, color in zip(STAGE_NAMES, STAGE_COLORS)], frameon=False, loc="upper center",
              bbox_to_anchor=(0.5, -0.18 - 0.35 / len(rows)), ncol=4, fontsize=8)
    ax.set_title(title)
    frame(ax), save(fig, name)


def versus():
    fig, ax = plt.subplots(figsize=(8.4, 3.6))
    cubes = [row[0] for row in PYRAMID]
    for column, name, color in ((1, "Box3D, один поток", WORSE), (2, "карта в начале M2", WAS), (3, "карта после шагов 1–2", BETTER)):
        values = [row[column] for row in PYRAMID]
        ax.plot(cubes, values, "-", color=color, linewidth=2, zorder=2)
        ax.plot(cubes, values, "o", color=color, markersize=8, markeredgecolor=SURFACE, markeredgewidth=2, zorder=3, label=name)
        if column == 2:
            continue  # прежнюю карту подписывать не нужно: она для сравнения
        for row in PYRAMID:
            higher = row[column] >= row[4 - column]  # подпись большего из двух подписанных значений — над точкой, меньшего — под ней
            ax.annotate(f"{ru(row[column], 1)} мс", (row[0], row[column]), xytext=(8, 6 if higher else -13), textcoords="offset points", color=MUTED,
                        fontsize=8)
    ax.set_xscale("log"), ax.set_yscale("log"), ax.set_xlim(700, 150000), ax.set_ylim(2, 2000)
    ax.set_xticks(cubes), ax.set_xticklabels([ru(c, 0) for c in cubes])
    ax.set_xlabel("кубов в пирамиде (шкала логарифмическая)"), ax.set_ylabel("мс на кадр")
    ax.legend(frameon=False, loc="upper left", fontsize=8)
    ax.grid(axis="y", color=GRID, linewidth=0.8)
    ax.set_title("Пирамида Box3D: 4 подшага, 30 Гц — его настройки по умолчанию")
    frame(ax), save(fig, "gpu-m2-box3d")


# Абляции: строки JSON прибора gpu-cubes (validation/studies/gpu_ablation.ps1 на свободной карте, 2026-11-25) — у полной сборки выключено по одному.
ABLATION = Path(__file__).resolve().parents[2] / "docs/reports/data/gpu-m2-ablation-2026-11-25.jsonl"
SCENE_TITLES = {"pyramid": "пирамида из 9 455 кубов, 4 подшага, 30 Гц", "rain": "дождь из 100 000 кубов, 8 подшагов, 60 Гц"}


def ablation():
    rows = [json.loads(line) for line in ABLATION.read_text(encoding="utf-8").splitlines() if line.strip()]
    fig, axes = plt.subplots(2, 2, figsize=(9.6, 6.4), gridspec_kw={"hspace": 0.55, "wspace": 0.08})
    for line, scene in zip(axes, ("pyramid", "rain")):
        runs = [r for r in rows if r["scene"] == scene]
        names = [r["label"] for r in runs][::-1]
        for ax, key, unit in ((line[0], "frame_ms", "мс на кадр"), (line[1], "overlap_mm", "наибольшее перекрытие, мм (шкала логарифмическая)")):
            values = [r[key] for r in runs][::-1]
            colors = [BETTER if name == "полная сборка" else WAS for name in names]
            ax.barh(range(len(values)), values, color=colors, height=0.62, edgecolor=SURFACE, linewidth=2)
            for y, value in enumerate(values):
                ax.annotate(ru(value, 1), (value, y), xytext=(4, 0), textcoords="offset points", va="center", color=MUTED, fontsize=8)
            if key == "overlap_mm":
                ax.set_xscale("log"), ax.set_xlim(0.8, 5000)
            else:
                ax.set_xlim(0, max(values) * 1.18)
            ax.set_yticks(range(len(names))), ax.set_yticklabels(names if key == "frame_ms" else [])
            ax.set_xlabel(unit), frame(ax)
        line[0].set_title(SCENE_TITLES[scene], loc="left")
    fig.suptitle("Абляции M2: у полной сборки (синяя) выключено по одному", x=0.02, ha="left", fontweight="bold")
    save(fig, "gpu-m2-ablation")


# Табло сравнения (validation/engines, сцены без сочленений, 16 вариантов): строки printRow приборов compare-box3d 4,
# compare-gpu 4 30 и compare-ours realtime 8 на свободной машине, 2026-11-25.
SCOREBOARD = Path(__file__).resolve().parents[2] / "docs/reports/data/gpu-m2-scoreboard-2026-11-25.jsonl"
ENGINES = [("box3d 4", "Box3D, 4 подшага", WORSE), ("gpu 4 30 Гц", "карта, 4 подшага, 30 Гц", BETTER), ("kinetica realtime 8", "наш CPU, быстрый шаг", AQUA)]


def scoreboard():
    rows = [json.loads(line) for line in SCOREBOARD.read_text(encoding="utf-8").splitlines() if line.strip()]
    scenes = list(dict.fromkeys(r["scene"] for r in rows))
    titles = {r["scene"]: r["title"] for r in rows}
    median = lambda values: sorted(values)[len(values) // 2]
    fig, axes = plt.subplots(1, 3, figsize=(10.4, 4.4), gridspec_kw={"wspace": 0.12})
    for ax, (key, unit) in zip(axes, (("overlap_mm", "перекрытие, мм"), ("drift_mm", "уход вбок, мм"), ("jitter_mm_s", "дрожь, мм/с"))):
        for offset, (engine, name, color) in zip((-0.2, 0, 0.2), ENGINES):
            for y, scene in enumerate(scenes):
                found = [r for r in rows if r["scene"] == scene and r["engine"] == engine]
                if found:
                    ax.plot(max(median(found[0]["numbers"][key]), 1e-3), y + offset, "o", color=color, markersize=7, markeredgecolor=SURFACE,
                            markeredgewidth=1.5, label=name if y == 0 else None)
        ax.set_xscale("log"), ax.set_yticks(range(len(scenes))), ax.set_yticklabels([titles[sc] for sc in scenes] if key == "overlap_mm" else [])
        ax.invert_yaxis(), ax.set_title(unit, loc="left", fontsize=9), ax.set_xlabel("ноль — у левого края", fontsize=8), frame(ax)
    axes[0].legend(frameon=False, loc="upper center", bbox_to_anchor=(1.6, -0.18), ncol=3, fontsize=8)
    fig.suptitle("Табло сравнения с Box3D: сцены без сочленений, медиана 16 вариантов, шкалы логарифмические", x=0.02, ha="left", fontweight="bold")
    save(fig, "gpu-m2-scoreboard")


# Устойчивость: ряды по времени (раз в 30 кадров) прибора gpu-cubes, сценарий validation/studies/gpu_stability.ps1, 2026-11-25.
STABILITY = Path(__file__).resolve().parents[2] / "docs/reports/data/gpu-m2-stability-2026-11-25.jsonl"


def stability():
    rows = [json.loads(line) for line in STABILITY.read_text(encoding="utf-8").splitlines() if line.strip()]
    groups = [("rain", "дождь из 100 000 кубов"), ("column", "одна колонна из 10 кубов")]
    colors = [BETTER, WORSE, AQUA, YELLOW]
    fig, axes = plt.subplots(2, 2, figsize=(10.4, 6.2), gridspec_kw={"hspace": 0.5, "wspace": 0.18})
    for line, (scene, title) in zip(axes, groups):
        labels = list(dict.fromkeys(r["label"] for r in rows if r["scene"] == scene))
        for ax, key, unit, scale in ((line[0], "overlap_mm", "наибольшее перекрытие, мм", "log"), (line[1], "drift_mm", "наибольший уход вбок, мм", "linear")):
            for label, color in zip(labels, colors):
                series = [r for r in rows if r["label"] == label]
                ax.plot([r["frame"] / 60 for r in series], [max(r[key], 0.05) for r in series], "-", color=color, linewidth=2, label=label)
            ax.set_yscale(scale), ax.set_xlabel("время, с", fontsize=8), ax.set_title(f"{title}: {unit}", loc="left", fontsize=9)
            ax.grid(axis="y", color=GRID, linewidth=0.8), frame(ax)
        line[0].legend(frameon=False, fontsize=7, loc="upper right")
    fig.suptitle("Устойчивость кубов на карте: перекрытие и уход вбок по времени", x=0.02, ha="left", fontweight="bold")
    save(fig, "gpu-m2-stability")


# Запуски решателя: время каждого (Nsight Compute, gpu__time_duration) против числа нитей, 400 запусков подряд, дождь из 100 000
# кубов на 50-м кадре и дальше; сценарий — validation/studies/gpu_launches.ps1, 2026-11-25. Nsight держит базовую частоту.
LAUNCHES = Path(__file__).resolve().parents[2] / "docs/reports/data/gpu-m2-solver-launches-2026-11-25.jsonl"


def launches():
    points = [json.loads(line) for line in LAUNCHES.read_text(encoding="utf-8").splitlines() if line.strip()]
    fig, (left, right) = plt.subplots(1, 2, figsize=(10.4, 3.8), gridspec_kw={"wspace": 0.3, "width_ratios": [1.4, 1]})
    left.plot([p["threads"] for p in points], [p["us"] for p in points], "o", color=BETTER, markersize=5, markeredgecolor=SURFACE, markeredgewidth=1, alpha=0.8)
    left.set_xscale("log"), left.set_yscale("log"), left.set_xlabel("нитей в запуске (пар в цвете)"), left.set_ylabel("мкс на запуск")
    left.set_title("время запуска решателя от его размера", loc="left", fontsize=9), left.grid(color=GRID, linewidth=0.8), frame(left)
    bands = [("до 256", 0, 256), ("257–4 096", 257, 4096), ("4 097–20 000", 4097, 20000), ("больше 20 000", 20001, 10**9)]
    total = sum(p["us"] for p in points)
    shares = [sum(p["us"] for p in points if lo <= p["threads"] <= hi) / total * 100 for _, lo, hi in bands]
    counts = [sum(1 for p in points if lo <= p["threads"] <= hi) for _, lo, hi in bands]
    right.barh(range(len(bands)), shares, color=BETTER, height=0.6, edgecolor=SURFACE, linewidth=2)
    for y, (share, count) in enumerate(zip(shares, counts)):
        right.annotate(f"{ru(share, 0)} % — {count} запусков", (share, y), xytext=(4, 0), textcoords="offset points", va="center", color=MUTED, fontsize=8)
    right.set_yticks(range(len(bands))), right.set_yticklabels([b[0] for b in bands]), right.set_xlim(0, 110), right.invert_yaxis()
    right.set_xlabel("доля времени решателя, %"), right.set_title("где время: по размеру запуска", loc="left", fontsize=9), frame(right)
    fig.suptitle("Решатель упирается в большие цвета, а не в число запусков", x=0.02, ha="left", fontweight="bold")
    save(fig, "gpu-m2-launches")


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
    stages(STEPS, "gpu-m2-stages", "Дождь из 100 000 кубов по стадиям после каждого шага (поиск пар и раскраска — меньше 2 мс)", 215,
           "мс на кадр: 8 подшагов, 60 Гц")
    stages(PYRAMID_STEPS, "gpu-m2-pyramid", "Пирамида из 73 810 кубов по стадиям: шаги 1–2", 190, "мс на кадр: 4 подшага, 30 Гц")
    versus(), overlap(), ablation(), scoreboard(), stability(), launches()
