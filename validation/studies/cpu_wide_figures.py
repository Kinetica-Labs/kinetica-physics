#!/usr/bin/env python3
"""Рисунки отчёта docs/reports/cpu-wide-solver-2026-12-07.md: широкий решатель массового режима на процессоре против Box3D.

Числа — строки prediction_check в docs/reports/data/gpu-scattered-heap-2026-12-06.jsonl (стенд, Xeon E5-2690 v3): попеременные
круги и счётчики xperf на дожде из 20 000 кубов, один поток; летящая куча — строка series «cpu-wide-flying». Запуск без ключей
переписывает docs/reports/figures/cpu-wide-frame.svg (и cpu-wide-flying.svg, если строка есть). Оформление — status_figures.py.
"""
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from status_figures import BETTER, INK, MUTED, WAS, frame, plt, ru, save

DATA = Path(__file__).resolve().parents[2] / "docs/reports/data/gpu-scattered-heap-2026-12-06.jsonl"
NAMES = ("до правки", "по 4 пары", "по 8 пар", "Box3D")
COLORS = (WAS, BETTER, BETTER, MUTED)


def rows():
    return [json.loads(line) for line in DATA.read_text(encoding="utf-8").splitlines() if line.strip()]


def counters():
    """Счётчики xperf: мс на кадр и команд на кадр (млрд) — последняя строка со счётчиками всех четырёх сборок."""
    row = next(r for r in reversed(rows()) if r.get("kind") == "prediction_check" and "по 8 пар" in r.get("runs", {}) and "instructions" in str(r["runs"]))
    runs = row["runs"]
    return [runs[name]["ms"] for name in NAMES], [runs[name]["instructions"] / 120 / 1e9 for name in NAMES]


def bars(ax, values, unit, digits, title):
    for y, (value, color) in enumerate(zip(values, COLORS)):
        ax.barh(y, value, height=0.62, color=color)
        ax.annotate(f"{ru(value, digits)} {unit}", (value, y), textcoords="offset points", xytext=(5, -3), fontsize=8, color=INK)
    ax.set_yticks(range(len(NAMES))), ax.set_yticklabels(NAMES), ax.set_ylim(len(NAMES) - 0.5, -0.5)
    ax.set_xlim(0, max(values) * 1.25), ax.set_title(title, fontsize=9), frame(ax)


def frameFigure():
    """Время кадра и команды на кадр: до правки, по 4 и по 8 пар, Box3D — один поток, дождь из 20 000 кубов."""
    ms, instructions = counters()
    fig, (left, right) = plt.subplots(1, 2, figsize=(10.4, 2.9), gridspec_kw={"wspace": 0.45})
    bars(left, ms, "мс", 1, "Время кадра, мс")
    bars(right, instructions, "млрд", 3, "Команд процессора на кадр, млрд")
    fig.suptitle("Дождь из 20 000 кубов, один поток (Xeon E5-2690 v3): решатель по одной паре, по 4 и по 8 пар разом, Box3D",
                 x=0.01, ha="left", fontsize=9, fontweight="bold", y=1.04)
    save(fig, "cpu-wide-frame")


def flyingFigure():
    """Летящая куча: мс на кадр на одном и на 12 потоках — до правки, по 4 и по 8 пар, Box3D."""
    series = [r for r in rows() if r.get("kind") == "series" and r.get("name") == "cpu-wide-flying"]
    if not series:
        return
    data = series[-1]
    fig, axes = plt.subplots(1, 2, figsize=(10.4, 2.9), gridspec_kw={"wspace": 0.45})
    for ax, key, title in zip(axes, ("threads_1", "threads_12"), ("один поток, мс на кадр", "12 потоков, мс на кадр")):
        bars(ax, [data[key][name] for name in NAMES], "мс", 1, title)
    fig.suptitle(data["title"], x=0.01, ha="left", fontsize=9, fontweight="bold", y=1.04)
    save(fig, "cpu-wide-flying")


if __name__ == "__main__":
    frameFigure()
    flyingFigure()
