#!/usr/bin/env python3
"""Рисунки отчёта docs/reports/gpu-robots-2026-12-06.md: роботы против точного ответа — Box3D, наш шаг, массовый режим

Числа — docs/reports/data/gpu-robot-joints-2026-12-06.jsonl (скорости машинки car_speed_sweep, поле машинок robot_field_law) и
следы docs/reports/data/gpu-robots-traces-2026-12-06.json (validation/robots.py --traces). Запуск без ключей переписывает
docs/reports/figures/gpu-robots-laws.svg и gpu-robots-field.svg. Оформление — status_figures.py.
"""
import json
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from status_figures import BETTER, INK, MUTED, WAS, frame, plt, ru, save

DATA = Path(__file__).resolve().parents[2] / "docs/reports/data"
ROLL = math.sin(math.pi / 24) / (math.pi / 24)
# движок следа: (подпись, цвет, толщина, сдвиг подписи конца линии по высоте, пт)
ENGINES = {"Box3D": ("Box3D", INK, 2, -3), "наш быстрый шаг": ("наш быстрый шаг", WAS, 1.4, -11), "массовый режим, карта": ("массовый режим (карта и процессор)", BETTER, 2, 4)}
# движок поля: (подпись, цвет, значок, сдвиг подписи последней точки по высоте, пт)
FIELD = {"Box3D": ("Box3D, 12 потоков", INK, "s", -3), "наш быстрый шаг": ("наш быстрый шаг, 12 потоков", WAS, "^", -3),
         "массовый режим, процессор": ("массовый режим, процессор, 12 потоков", MUTED, "D", 3), "массовый режим, карта": ("массовый режим, карта", BETTER, "o", -9)}


def thousands(count):
    return f"{count:,}".replace(",", "\u202f")


def speedPanel(ax, traces):
    """Скорость кузова по времени: разность мест через 12 кадров."""
    for engine, (label, color, width, _) in ENGINES.items():
        x = traces[f"{engine}|car"]["x"]
        ax.plot([(k + 6) / 60 for k in range(len(x) - 12)], [(x[k + 12] - x[k]) * 5 for k in range(len(x) - 12)], color=color, linewidth=width, label=label)
    ax.axhline(ROLL, color=MUTED, linewidth=1, linestyle="--"), ax.annotate(f"точно {ru(ROLL, 4)}", (0.05, ROLL), textcoords="offset points", xytext=(0, 4), fontsize=8, color=MUTED)
    ax.set_xlabel("время, с", fontsize=8), ax.set_ylim(0, 1.1)
    ax.set_title("Машинка, 1 м/с: скорость кузова, м/с", loc="left", fontsize=9), frame(ax), ax.legend(fontsize=8, frameon=False, loc="lower right")


def sidePanel(ax, traces):
    """Увод вбок по пути: сцена зеркальна, точный ответ — ноль."""
    for engine, (label, color, width, shift) in ENGINES.items():
        x, z = traces[f"{engine}|car"]["x"], [1000 * z for z in traces[f"{engine}|car"]["z"]]
        ax.plot(x, z, color=color, linewidth=width)
        ax.annotate(f"{ru(z[-1], 0)} мм", (x[-1], z[-1]), textcoords="offset points", xytext=(4, shift), fontsize=8, color=color)
    ax.axhline(0, color=MUTED, linewidth=1, linestyle="--"), ax.set_xlabel("путь кузова, м", fontsize=8), ax.set_xlim(0, 4.6)
    ax.set_title("Увод вбок, мм (точно — ноль)", loc="left", fontsize=9), frame(ax)


def sweepPanel(ax, sweep):
    """Доля точного пути за 3 с от заданной скорости."""
    for key, label, color in (("box3d", "Box3D", INK), ("mass_mode", "массовый режим", BETTER)):
        speeds = sorted(sweep[key], key=float)
        share = [100 * sweep[key][v]["path_m"] / sweep[key][v]["exact_m"] for v in speeds]
        ax.plot([float(v) for v in speeds], share, color=color, marker="o", markersize=6, linewidth=2, markeredgecolor="white", label=label)
        ax.annotate(f"{ru(share[-1], 0)} %", (float(speeds[-1]), share[-1]), textcoords="offset points", xytext=(6, -3), fontsize=8, color=color)
    ax.axhspan(98, 102, color=MUTED, alpha=0.15), ax.set_xlabel("заданная скорость, м/с", fontsize=8), ax.set_ylim(60, 104), ax.set_xlim(0, 2.3)
    ax.set_title("Пройдено от точного пути, % (полоса — допуск 2 %)", loc="left", fontsize=9), frame(ax), ax.legend(fontsize=8, frameon=False, loc="lower left")


def laws(rows, traces):
    fig, (speed, side, sweep) = plt.subplots(1, 3, figsize=(13.2, 3.7), gridspec_kw={"wspace": 0.3})
    speedPanel(speed, traces), sidePanel(side, traces), sweepPanel(sweep, next(r for r in rows if r["kind"] == "car_speed_sweep"))
    fig.suptitle("Одна и та же машинка из выпуклых кусков: Box3D отстаёт и уходит вбок, наши шаги держат закон", x=0.02, y=1.03, ha="left", fontweight="bold")
    save(fig, "gpu-robots-laws")


def field(rows):
    """Поле машинок: время кадра от числа машинок; в подписи линии — сколько машинок самого большого поля держит законы."""
    runs = [r for r in rows if r["kind"] == "robot_field_law"]
    fig, ax = plt.subplots(figsize=(10.6, 4.2))
    for engine, (label, color, marker, shift) in FIELD.items():
        mine = [r for _, r in sorted({r["cars"]: r for r in runs if r["engine"] == engine}.items())]  # повторный замер заменяет прежний
        last = mine[-1]
        ax.plot([r["cars"] for r in mine], [r["ms_frame"] for r in mine], color=color, marker=marker, markersize=6, linewidth=2, markeredgecolor="white",
                label=f"{label}: законы держат {thousands(last['holding'])} из {thousands(last['cars'])}")
        ax.annotate(f"{ru(last['ms_frame'], 0)} мс", (last["cars"], last["ms_frame"]), textcoords="offset points", xytext=(7, shift), fontsize=8, color=color)
    ax.axhline(1000 / 60, color=MUTED, linewidth=1, linestyle="--")
    ax.annotate("60 кадров в секунду", (3.5e4, 1000 / 60), textcoords="offset points", xytext=(0, 4), ha="right", fontsize=8, color=MUTED)
    ax.set_xscale("log"), ax.set_yscale("log"), ax.set_xlabel("машинок в поле (логарифмическая ось); у каждой кузов, 4 мотора и 20 выпуклых кусков", fontsize=8)
    ax.set_xlim(6, 4e4), ax.set_title("Поле машинок: время кадра, мс (логарифмическая ось)", loc="left", fontsize=9), frame(ax)
    ax.legend(fontsize=8, frameon=False, loc="center left", bbox_to_anchor=(1.01, 0.5))
    save(fig, "gpu-robots-field")


if __name__ == "__main__":
    rows = [json.loads(line) for line in (DATA / "gpu-robot-joints-2026-12-06.jsonl").read_text(encoding="utf-8").splitlines()]
    laws(rows, json.loads((DATA / "gpu-robots-traces-2026-12-06.json").read_text(encoding="utf-8")))
    field(rows)
