#!/usr/bin/env python3
"""Рисунки отчёта docs/reports/gpu-sleep-2026-12-07.md: сон островов в массовом режиме на куче из 100 000 кубов

Числа — docs/reports/data/gpu-scattered-heap-2026-12-06.jsonl, строки series (берутся последние): два прогона одной сцены на
свободной карте (дождь, 49 взрывов на кадрах 150–630, покой; вокруг ящика земля) — без сна и со сном; время последнего кадра
каждых 60, число спящих тел, стадии кадра по окнам в 60 кадров. Запуск без ключей переписывает docs/reports/figures/gpu-sleep-heap.svg и
gpu-sleep-stages.svg. Оформление — status_figures.py.
"""
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from status_figures import BETTER, INK, MUTED, WAS, frame, plt, ru, save

DATA = Path(__file__).resolve().parents[2] / "docs/reports/data/gpu-scattered-heap-2026-12-06.jsonl"
BLASTS = (150, 630)  # кадры первого и последнего взрыва
STAGES = {"pairs": "поиск пар", "points": "точки контакта", "coloring": "раскраска и острова", "solver": "решатель"}


def heap(awake, sleep):
    """Сверху — время кадра по ходу сцены без сна и со сном; снизу — сколько тел спит (прогон со сном)."""
    fig, (top, low) = plt.subplots(2, 1, figsize=(10.4, 5.6), sharex=True, gridspec_kw={"height_ratios": (3, 2)})
    for run, color, label in ((awake, WAS, "без сна"), (sleep, BETTER, "со сном")):
        top.plot(run["frames"], run["frame_ms"], color=color, linewidth=2, marker="o", markersize=3.5, markeredgecolor="white", label=label)
        top.annotate(f"{label}: {ru(run['frame_ms'][-1], 1)} мс", (run["frames"][-1], run["frame_ms"][-1]), textcoords="offset points", xytext=(7, -3), fontsize=8, color=INK)
    low.plot(sleep["frames"], [n / 1000 for n in sleep["asleep"]], color=BETTER, linewidth=2, marker="o", markersize=3.5, markeredgecolor="white")
    low.annotate(f"{ru(sleep['asleep'][-1] / 1000, 1)} тыс. — все кубы", (sleep["frames"][-1], sleep["asleep"][-1] / 1000), textcoords="offset points", xytext=(-8, -14), ha="right", fontsize=8, color=INK)
    for ax in (top, low):
        ax.axvspan(*BLASTS, color=MUTED, alpha=0.08, linewidth=0), frame(ax), ax.set_xlim(40, 1760)
    top.annotate("49 взрывов", (sum(BLASTS) / 2, 4), ha="center", fontsize=8, color=MUTED)
    top.set_ylabel("время кадра, мс", fontsize=8), top.set_ylim(0, 165)
    low.set_ylabel("спит тел, тыс.", fontsize=8), low.set_ylim(-4, 110), low.set_xlabel("кадр сцены (60 кадров — секунда)", fontsize=8)
    top.set_title("Куча из 100 000 кубов: дождь, взрывы, покой — время кадра на RTX 3050 без сна и со сном", loc="left", fontsize=9, fontweight="bold")
    save(fig, "gpu-sleep-heap")


def window(run, frame_number):
    """Стадии кадра, мс, в окне из 60 кадров, которое кончается кадром frame_number."""
    at = run["stage_frames"].index(frame_number)
    return {key: run["stages_ms"][key][at] for key in STAGES}


def stages(awake, sleep):
    """Стадии кадра лежащей кучи в кадрах 1441–1500: остров не спит (прогон без сна) и спит (прогон со сном)."""
    was, now = window(awake, 1500), window(sleep, 1500)
    fig, ax = plt.subplots(figsize=(10.4, 3.2))
    for row, key in enumerate(STAGES):
        for shift, value, color in ((-0.19, was[key], WAS), (0.19, now[key], BETTER)):
            ax.barh(row + shift, value, height=0.34, color=color)
            ax.annotate(f"{ru(value, 1)} мс", (value, row + shift), textcoords="offset points", xytext=(5, -3), fontsize=8, color=INK)
    ax.set_yticks(range(len(STAGES))), ax.set_yticklabels(STAGES.values()), ax.set_ylim(len(STAGES) - 0.5, -0.5), ax.set_xlim(0, 80)
    ax.set_xlabel("мс на кадр", fontsize=8), frame(ax)
    ax.legend([plt.Rectangle((0, 0), 1, 1, color=color) for color in (WAS, BETTER)],
              [f"куча лежит, остров не спит: {ru(sum(was.values()), 1)} мс на кадр", f"куча спит: {ru(sum(now.values()), 1)} мс на кадр"], fontsize=8, frameon=False, loc="upper right")
    ax.set_title("Стадии кадра лежащей кучи из 100 000 кубов (433 тысячи пар с точками): без сна и во сне", loc="left", fontsize=9, fontweight="bold")
    save(fig, "gpu-sleep-stages")


if __name__ == "__main__":
    runs = {row["sleep"]: row for row in map(json.loads, DATA.read_text(encoding="utf-8").splitlines()) if row["kind"] == "series"}
    heap(runs[False], runs[True]), stages(runs[False], runs[True])
