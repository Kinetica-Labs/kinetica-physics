#!/usr/bin/env python3
"""Рисунки отчёта docs/reports/gpu-bodies-2026-12-06.md: силы извне и ведомые тела — Box3D, наш шаг, массовый режим

Числа — docs/reports/data/gpu-robot-bodies-2026-12-06.jsonl: законы семи сцен (robot_law, validation/robots.py --scenes …),
ведомая площадка с N кубами до правки раскраски и после неё (led_platform, led_platform_after — validation/studies/led_platform.py)
и те же кубы на неподвижном полу (floor_control, floor_control_after).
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
# движок: (подпись, цвет, значок)
ENGINES = {"Box3D": ("Box3D", INK, "s"), "наш быстрый шаг": ("наш быстрый шаг", WAS, "^"), "наш точный шаг": ("наш точный шаг", MUTED, "D"),
           "массовый режим, процессор": ("массовый режим, процессор", MUTED, "D"), "массовый режим, карта": ("массовый режим, карта", BETTER, "o")}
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
        label, color, marker = ENGINES[engine]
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


def spread(ax, labels, gap=10):
    """Подписи концов линий (x, y, текст, цвет) — справа от точки, раздвинутые по высоте не ближе gap пунктов."""
    points = sorted((ax.transData.transform((x, y))[1] * 72 / ax.figure.dpi, x, y, text, color) for x, y, text, color in labels)
    level = -1e9
    for at, x, y, text, color in points:
        level = max(at, level + gap)
        ax.annotate(text, (x, y), textcoords="offset points", xytext=(7, level - at - 3), fontsize=8, color=color)


def platform(rows):
    """Время кадра от числа кубов на ведомой площадке — до правки раскраски (ведомое тело занимало по цвету на пару) и после неё;
    штрих — те же кубы массового режима на неподвижном полу."""
    fig, axes = plt.subplots(1, 2, figsize=(10.4, 4.6), sharey=True)
    ends = []  # подписи концов линий каждой панели: расставляются после вёрстки, когда известна высота осей
    for ax, kind, control, title in zip(axes, ("led_platform", "led_platform_after"), ("floor_control", "floor_control_after"), ("до правки: ведомое тело занимает по цвету на пару", "после правки: ведомое тело цвета не занимает")):
        floor = next(r for r in rows if r["kind"] == control)["ms_frame"]
        counts, labels = sorted(floor, key=int), []
        for engine in PLATFORM:
            label, color, marker = ENGINES[engine]
            mine = sorted((r for r in rows if r["kind"] == kind and r["engine"] == engine), key=lambda r: r["riders"])
            ax.plot([r["riders"] for r in mine], [r["ms_frame"] for r in mine], color=color, marker=marker, markersize=6, linewidth=2, markeredgecolor="white", label=label)
            labels.append((mine[-1]["riders"], mine[-1]["ms_frame"], f"{ru(mine[-1]['ms_frame'], 1)} мс", color))
            if engine.startswith("массовый"):
                ax.plot([int(c) for c in counts], [floor[c][engine] for c in counts], color=color, marker=marker, markersize=4, linewidth=1.2, linestyle="--", markeredgecolor="white",
                        label=f"{label}: кубы на неподвижном полу")
        ax.set_xscale("log"), ax.set_yscale("log"), ax.set_xlim(2.4, 4200), ax.set_ylim(0.03, 150), ax.set_xlabel("кубов на одной ведомой площадке (логарифмическая ось)", fontsize=8)
        ax.set_title(title, loc="left", fontsize=8, fontweight="normal", color=MUTED), frame(ax), ends.append(labels)
    fig.suptitle("Ведомая площадка с кубами: время кадра, мс (логарифмическая ось); закон отставания держат все", x=0.01, ha="left", fontsize=9, fontweight="bold")
    fig.legend(*axes[0].get_legend_handles_labels(), fontsize=8, frameon=False, loc="lower center", ncol=3, bbox_to_anchor=(0.5, -0.09))
    fig.tight_layout(rect=(0, 0, 1, 0.97))
    for ax, labels in zip(axes, ends):
        spread(ax, labels)
    save(fig, "gpu-bodies-platform")


if __name__ == "__main__":
    rows = [json.loads(line) for line in DATA.read_text(encoding="utf-8").splitlines()]
    laws(rows), platform(rows)
