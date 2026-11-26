#!/usr/bin/env python3
"""Рисунки отчёта docs/reports/gpu-islands-2026-11-26.md: малые острова в общей памяти карты (A2a, H127–H129).

Числа — строки docs/reports/data/gpu-islands-timing-2026-11-26.jsonl (прибор gpu-cubes, стадии кадра, попеременно на чистой
карте), gpu-islands-nsight-2026-11-26.jsonl (Nsight Compute по ядру островов) и gpu-timeline-2026-11-26.jsonl (Nsight Systems:
операции одного кадра на ленте времени). Запуск без ключей переписывает
docs/reports/figures/gpu-islands-*.svg; --png кладёт рядом png. Оформление и цвета — status_figures.py и gpu_figures.py.
"""
import json
import sys
from pathlib import Path

from matplotlib.patches import Patch

sys.path.insert(0, str(Path(__file__).resolve().parent))
from gpu_figures import STAGE_COLORS, STAGE_NAMES
from status_figures import BETTER, GRID, INK, MUTED, WAS, frame, plt, ru, save

DATA = Path(__file__).resolve().parents[2] / "docs/reports/data"
MODES = ["проходы по карте", "острова, общие цвета (бит в бит)", "острова, перекраска пачки"]


def rows(name):
    return [json.loads(line) for line in (DATA / name).read_text(encoding="utf-8").splitlines() if line.strip()]


def solver():
    """Решатель по режимам (точки — четыре прогона, полоса — наименьший) и стадии кадра лучшего прогона."""
    data = rows("gpu-islands-timing-2026-11-26.jsonl")
    fig, (left, right) = plt.subplots(1, 2, figsize=(10.4, 3.4), gridspec_kw={"wspace": 0.55, "width_ratios": [1, 1.25]})
    best = []
    for y, mode in enumerate(MODES):
        runs = [r["stages_ms"] for r in data if r["mode"] == mode]
        fastest = min(runs, key=lambda s: s[3])
        best.append(fastest)
        left.barh(y, fastest[3], height=0.56, color=WAS if y == 0 else BETTER, edgecolor="white", linewidth=2)
        left.plot([s[3] for s in runs], [y] * len(runs), "o", color=INK, markersize=4, alpha=0.6)
        left.annotate(f"{ru(fastest[3], 1)} мс", (max(s[3] for s in runs), y), xytext=(6, 0), textcoords="offset points", va="center", fontsize=8, color=INK)
    left.set_yticks(range(len(MODES))), left.set_yticklabels(MODES, fontsize=8), left.invert_yaxis(), left.set_xlim(0, 25)
    left.set_xlabel("мс на кадр", fontsize=8), left.set_title("решатель: точки — 4 прогона, полоса — наименьший", loc="left", fontsize=9)
    left.grid(axis="x", color=GRID, linewidth=0.8), frame(left)
    for y, stages in enumerate(best):
        start = 0.0
        for value, color in zip(stages, STAGE_COLORS):
            right.barh(y, value, left=start, height=0.56, color=color, edgecolor="white", linewidth=2)
            start += value
        right.annotate(f"{ru(start, 1)} мс", (start, y), xytext=(6, 0), textcoords="offset points", va="center", fontsize=8, color=INK, fontweight="bold")
    right.set_yticks(range(len(MODES))), right.set_yticklabels([]), right.invert_yaxis(), right.set_xlim(0, 36)
    right.set_xlabel("мс на кадр", fontsize=8), right.set_title("кадр по стадиям (лучший прогон)", loc="left", fontsize=9)
    right.legend(handles=[Patch(color=c, label=n) for n, c in zip(STAGE_NAMES, STAGE_COLORS)], frameon=False, fontsize=7.5, ncol=4,
                 loc="upper center", bbox_to_anchor=(0.45, -0.22))
    right.grid(axis="x", color=GRID, linewidth=0.8), frame(right)
    fig.suptitle("Дождь из 100 000 кубов: решатель −34 %, кадр −21 %", x=0.02, ha="left", fontweight="bold")
    save(fig, "gpu-islands-solver")


def nsight():
    """Мерки ядра островов по шагам: четыре малые панели, у каждой своя ось."""
    data = rows("gpu-islands-nsight-2026-11-26.jsonl")
    names = ["остров\nна варп", "пачки", "шаг\n81 слово", "перекраска"]
    panels = [("active_threads_per_instruction", "активных нитей на команду (из 32)", None),
              ("occupancy_pct", "занятость, % варпов", None),
              ("instructions_millions", "команд за кадр, млн", None),
              ("dram_read_mb", "память карты: чтение за кадр, МБ", None)]
    fig, grid = plt.subplots(2, 2, figsize=(10.4, 6.0), gridspec_kw={"wspace": 0.2, "hspace": 0.55})
    axes = grid.flatten()
    for ax, (key, title, _) in zip(axes, panels):
        xs = [i for i, r in enumerate(data) if r[key] is not None]
        vs = [data[i][key] for i in xs]
        ax.bar(xs, vs, width=0.62, color=BETTER, edgecolor="white", linewidth=2)
        for x, v in zip(xs, vs):
            ax.annotate(ru(v, 1), (x, v), xytext=(0, 3), textcoords="offset points", ha="center", fontsize=7.5, color=INK)
        ax.set_xticks(range(len(names))), ax.set_xticklabels(names, fontsize=8), ax.set_ylim(0, max(vs) * 1.3)
        ax.set_title(title, loc="left", fontsize=8.5), ax.grid(axis="y", color=GRID, linewidth=0.8), frame(ax)
    axes[3].set_ylim(0, 32)
    axes[3].text(0.02, 0.97, "проходы по карте: ~1 400 МБ (расчёт по полям пары, не замер)", transform=axes[3].transAxes, ha="left", va="top", fontsize=7.5, color=MUTED)
    fig.suptitle("Ядро островов в Nsight: память ушла, упор — занятость и задержки", x=0.02, ha="left", fontweight="bold")
    save(fig, "gpu-islands-nsight")


# Группы операций на ленте: подпись и цвет (категориальные слоты по порядку); остальное — серым.
GROUPS = [("решатель", ("cubeSolvePairs", "cubeSolveIslands", "cubeIntegrate")), ("точки контакта", ("cubeManifolds",)),
          ("раскраска и острова", ("cubeInherit", "cubeClaim", "cubeTakeColor", "cubeColor", "cubeCopy", "cubeIsland", "cubeCompact", "cubeClear")),
          ("чтения и записи карта ↔ процессор", ("[CUDA memcpy",))]


def timeline():
    """Лента времени одного кадра (Nsight Systems): операции карты по времени; белое между ними — карта стоит."""
    data = rows("gpu-timeline-2026-11-26.jsonl")
    modes = ["проходы по карте", "острова"]
    fig, axes = plt.subplots(2, 1, figsize=(10.4, 3.6), sharex=True, gridspec_kw={"hspace": 0.6})
    for ax, mode in zip(axes, modes):
        ops = [r for r in data if r["mode"] == mode and "name" in r]
        end = next(r["frame_end_ms"] for r in data if r["mode"] == mode and "frame_end_ms" in r)
        for r in ops:
            color = next((c for (name, keys), c in zip(GROUPS, STAGE_COLORS) if r["name"].startswith(keys)), WAS)
            ax.broken_barh([(r["start_ms"], max(r["duration_ms"], 0.004))], (0, 1), facecolors=color, linewidth=0)
        busy = sum(r["duration_ms"] for r in ops)
        ax.set_xlim(0, end), ax.set_ylim(0, 1), ax.set_yticks([])
        ax.set_title(f"{mode}: кадр {ru(end, 1)} мс, операций {len(ops)}, сумма их времени {ru(busy, 1)} мс", loc="left", fontsize=9)
        frame(ax)
    axes[1].set_xlabel("время от начала кадра, мс (под профилировщиком)", fontsize=8)
    axes[1].legend(handles=[Patch(color=c, label=n) for (n, _), c in zip(GROUPS, STAGE_COLORS)] + [Patch(color=WAS, label="прочее")], frameon=False,
                   fontsize=7.5, ncol=5, loc="upper center", bbox_to_anchor=(0.5, -0.55))
    fig.suptitle("Лента времени карты, один кадр: белые щели — карта ждёт", x=0.02, ha="left", fontweight="bold")
    save(fig, "gpu-islands-timeline")


if __name__ == "__main__":
    solver(), nsight(), timeline()
