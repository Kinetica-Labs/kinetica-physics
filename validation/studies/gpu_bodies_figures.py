#!/usr/bin/env python3
"""Рисунки отчёта docs/reports/gpu-bodies-2026-12-06.md: силы извне и ведомые тела — Box3D, наш шаг, массовый режим

Числа — docs/reports/data/gpu-robot-bodies-2026-12-06.jsonl: законы семи сцен (robot_law, validation/robots.py --scenes …),
ведомая площадка с N кубами (led_platform, validation/studies/led_platform.py) и те же кубы на неподвижном полу (floor_control).
Допуски законов — validation/robots.py. Запуск без ключей переписывает docs/reports/figures/gpu-bodies-laws.svg и
gpu-bodies-platform.svg. Оформление — status_figures.py.
"""
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import robots
from status_figures import BETTER, INK, MUTED, WAS, frame, plt, ru, save

DATA = Path(__file__).resolve().parents[2] / "docs/reports/data/gpu-robot-bodies-2026-12-06.jsonl"
SCENES = ("drone", "hover", "shove", "hold", "belt", "hoist", "pusher")
# движок: (подпись, цвет, значок, сдвиг подписи последней точки по высоте, пт)
ENGINES = {"Box3D": ("Box3D", INK, "s", -3), "наш быстрый шаг": ("наш быстрый шаг", WAS, "^", 5), "наш точный шаг": ("наш точный шаг", MUTED, "D", 0),
           "массовый режим, процессор": ("массовый режим, процессор", MUTED, "D", -10), "массовый режим, карта": ("массовый режим, карта", BETTER, "o", -3)}
LAWS = ("Box3D", "наш быстрый шаг", "наш точный шаг", "массовый режим, карта")  # карта и процессор дают одни числа
PLATFORM = ("Box3D", "наш быстрый шаг", "массовый режим, процессор", "массовый режим, карта")
CLIP = 1.6  # доля допуска, дальше которой точка рисуется у края с числом


def laws(rows):
    """Каждый закон семи сцен — строка; точка — какую долю допуска заняла ошибка движка (1 — граница допуска). Движки в строке
    разнесены по высоте, чтобы точки у нуля не закрывали друг друга."""
    numbers = {(r["engine"], r["scene"]): r["numbers"] for r in rows if r["kind"] == "robot_law"}
    lines = [(scene, law, exact, tolerance) for scene in SCENES for law, (exact, tolerance) in robots.SCENES[scene][2].items()]
    fig, ax = plt.subplots(figsize=(10.4, 0.27 * len(lines) + 1.2))
    for k, engine in enumerate(LAWS):
        label, color, marker, _ = ENGINES[engine]
        level = [row + 0.18 * (k - 1.5) for row in range(len(lines))]
        share = [abs(numbers[engine, scene][law] - exact) / tolerance for scene, law, exact, tolerance in lines]
        ax.scatter([min(s, CLIP) for s in share], level, color=color, marker=marker, s=20, edgecolors="white", linewidths=0.4, zorder=3,
                   label="массовый режим (карта и процессор)" if engine == "массовый режим, карта" else label)
        for row, s in enumerate(share):
            if s > 1:
                ax.annotate(f"{ru(s, 1)} допуска", (min(s, CLIP), level[row]), textcoords="offset points", xytext=(7, -3), fontsize=8, color=color)
    ax.axvline(1, color=MUTED, linewidth=1, linestyle="--"), ax.annotate("граница допуска", (1, 1), textcoords="offset points", xytext=(5, -3), fontsize=8, color=MUTED)
    ax.set_yticks(range(len(lines))), ax.set_yticklabels([f"{robots.SCENES[scene][0]} — {law}" if k == 0 or lines[k - 1][0] != scene else law for k, (scene, law, *_) in enumerate(lines)], fontsize=8)
    for k in range(1, len(lines)):
        if lines[k][0] != lines[k - 1][0]:
            ax.axhline(k - 0.5, color=MUTED, linewidth=0.5, alpha=0.4)
    ax.set_ylim(len(lines) - 0.5, -0.5), ax.set_xlim(-0.03, CLIP + 0.35), ax.set_xlabel("ошибка в долях допуска закона (0 — точный ответ)", fontsize=8)
    ax.set_xticks([0, 0.5, 1, 1.5]), ax.set_xticklabels(["0", "0,5", "1", "1,5"])
    ax.set_title(f"Силы извне и ведомые тела: {len(lines)} законов семи сцен, ошибка в долях допуска", loc="left", fontsize=9, fontweight="bold")
    frame(ax), ax.legend(fontsize=8, frameon=False, loc="center left", bbox_to_anchor=(1.01, 0.5))
    save(fig, "gpu-bodies-laws")


def platform(rows):
    """Время кадра от числа кубов на ведомой площадке; штрих — те же кубы массового режима на неподвижном полу."""
    runs, floor = [r for r in rows if r["kind"] == "led_platform"], next(r for r in rows if r["kind"] == "floor_control")["ms_frame"]
    fig, ax = plt.subplots(figsize=(10.4, 4.3))
    for engine in PLATFORM:
        label, color, marker, shift = ENGINES[engine]
        mine = sorted((r for r in runs if r["engine"] == engine), key=lambda r: r["riders"])
        ax.plot([r["riders"] for r in mine], [r["ms_frame"] for r in mine], color=color, marker=marker, markersize=6, linewidth=2, markeredgecolor="white", label=label)
        ax.annotate(f"{ru(mine[-1]['ms_frame'], 1)} мс", (mine[-1]["riders"], mine[-1]["ms_frame"]), textcoords="offset points", xytext=(7, shift), fontsize=8, color=color)
        if engine.startswith("массовый"):
            counts = sorted(floor, key=int)
            ax.plot([int(c) for c in counts], [floor[c][engine] for c in counts], color=color, marker=marker, markersize=4, linewidth=1.2, linestyle="--", markeredgecolor="white",
                    label=f"{label}: кубы на неподвижном полу")
            ax.annotate(f"{ru(floor[counts[-1]][engine], 1)} мс", (int(counts[-1]), floor[counts[-1]][engine]), textcoords="offset points", xytext=(7, 4 if engine.endswith("процессор") else -9),
                        fontsize=8, color=color)
    ax.set_xscale("log"), ax.set_yscale("log"), ax.set_xlim(2.4, 2600), ax.set_xlabel("кубов на одной ведомой площадке (логарифмическая ось)", fontsize=8)
    ax.set_title("Ведомая площадка с кубами: время кадра, мс (логарифмическая ось); закон отставания держат все", loc="left", fontsize=9, fontweight="bold")
    frame(ax), ax.legend(fontsize=8, frameon=False, loc="center left", bbox_to_anchor=(1.01, 0.5))
    save(fig, "gpu-bodies-platform")


if __name__ == "__main__":
    rows = [json.loads(line) for line in DATA.read_text(encoding="utf-8").splitlines()]
    laws(rows), platform(rows)
