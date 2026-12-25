#!/usr/bin/env python3
"""Рисунок отчёта docs/reports/cpu-mass-mode-2026-12-06.md: массовый режим на процессоре — цена кадра и куда она уходит

Числа — docs/reports/data/cpu-mass-mode-2026-12-06.jsonl: средние трёх попеременных раундов дождя из 20 000 кубов (host_rounds)
и время ядер на одном потоке за 180 кадров (host_cheap_measures_run). Запуск без ключей переписывает
docs/reports/figures/cpu-mass-mode.svg. Оформление — status_figures.py.
"""
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from status_figures import BETTER, INK, MUTED, WAS, frame, plt, ru, save

DATA = Path(__file__).resolve().parents[2] / "docs/reports/data/cpu-mass-mode-2026-12-06.jsonl"
FRAMES = 180
# строка: (ключ времени, ключ осадки, подпись, цвет)
ENGINES = (("ours-12", "ours", "наш прежний шаг\nна процессоре", WAS), ("host-rigid-12", "host_rigid", "массовый режим на процессоре,\nжёсткие острова", BETTER),
           ("host-soft-12", "host_soft", "массовый режим на процессоре,\nмягкий контакт", BETTER), ("box3d-12", "box3d", "Box3D", INK),
           ("gpu-soft", "gpu_soft", "массовый режим на видеокарте,\nмягкий контакт", WAS))
KERNELS = (("cubeSolveIslands", "решение малых островов"), ("cubeManifolds", "точки контакта"), ("cubeCopyPairs", "перенос пар между кадрами"))


def costPanel(ax, rounds):
    """Время кадра и осадка верхнего слоя: чем ниже строка, тем быстрее."""
    for row, (key, sink, label, color) in enumerate(ENGINES):
        value = rounds["mean_ms"][key]
        ax.barh(row, value, height=0.5, color=color)
        ax.annotate(f"{ru(value, 1)} мс · осадка {ru(rounds['top_sink_mm'][sink], 4)} мм", (value, row), textcoords="offset points", xytext=(6, -3), fontsize=8, color=INK)
    ax.set_yticks(range(len(ENGINES)), [label for _, _, label, _ in ENGINES], fontsize=8), ax.invert_yaxis(), ax.set_xlim(0, 240)
    ax.set_xlabel("время кадра, мс (12 потоков; меньше — лучше)", fontsize=8)
    ax.set_title("Дождь из 20 000 кубов: цена кадра и ошибка", loc="left", fontsize=9), frame(ax)


def kernelPanel(ax, cheap):
    """Куда уходит кадр одного потока: три самых дорогих ядра и всё остальное."""
    kernels, total = cheap["inline"]["kernels_ms_1_thread_180_frames"], cheap["inline"]["frame_ms_1_thread"][1]
    parts = [(label, kernels[key][1] / FRAMES) for key, label in KERNELS]
    parts.append(("всё остальное", total - sum(value for _, value in parts)))
    for row, (label, value) in enumerate(parts):
        ax.barh(row, value, height=0.5, color=BETTER if row == 0 else MUTED)
        ax.annotate(f"{ru(value, 1)} мс — {ru(100 * value / total, 0)} %", (value, row), textcoords="offset points", xytext=(6, -3), fontsize=8, color=INK)
    ax.set_yticks(range(len(parts)), [label for label, _ in parts], fontsize=8), ax.invert_yaxis(), ax.set_xlim(0, 200)
    ax.set_xlabel(f"время на кадр, мс (один поток, кадр {ru(total, 0)} мс)", fontsize=8)
    ax.set_title("Куда уходит кадр на процессоре", loc="left", fontsize=9), frame(ax)


def massMode():
    rows = [json.loads(line) for line in DATA.read_text(encoding="utf-8").splitlines()]
    rounds, cheap = (next(r for r in rows if r["kind"] == kind) for kind in ("host_rounds", "host_cheap_measures_run"))
    fig, (cost, kernels) = plt.subplots(1, 2, figsize=(11.4, 3.9), gridspec_kw={"wspace": 0.75, "width_ratios": (1.25, 1)})
    costPanel(cost, rounds), kernelPanel(kernels, cheap)
    fig.suptitle("Массовый режим на процессоре: в 6 раз быстрее прежнего шага, втрое медленнее Box3D", x=0.02, y=1.02, ha="left", fontweight="bold")
    save(fig, "cpu-mass-mode")


if __name__ == "__main__":
    massMode()
