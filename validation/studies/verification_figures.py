#!/usr/bin/env python3
"""Рисунок отчёта docs/reports/verification-methods-2026-12-03.md: уход момента импульса роя без тяжести у трёх движков.

Числа — docs/reports/data/verification-2026-12-03.jsonl (программы compare-gpu, compare-box3d, compare-ours с ключами FREE,
GRAVITY=0, TRACE=1; стенд). Запуск без ключей переписывает docs/reports/figures/verification-*.svg. Оформление — status_figures.py.
"""
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from status_figures import BETTER, GRID, INK, MUTED, WAS, plt, ru, save

DATA = Path(__file__).resolve().parents[2] / "docs/reports/data/verification-2026-12-03.jsonl"
ENGINES = (("box3d", "Box3D", WAS), ("gpu", "наша карта", BETTER), ("ours", "наш шаг на процессоре", INK))
FLOOR = 2.4e-6  # уход у роя без столкновений: разрешение прибора (состояние во float, шесть знаков следа)


def angular():
    """Наибольший уход момента импульса за 300 кадров в долях начального — от числа кубов."""
    rows = [json.loads(line) for line in DATA.read_text(encoding="utf-8").splitlines() if '"kind": "swarm_invariants"' in line]
    rows = [r for r in rows if not r["apart"] and r["frames"] == 300]
    fig, ax = plt.subplots(figsize=(8.6, 4.0))
    for key, name, color in ENGINES:
        part = sorted((r for r in rows if r["engine"] == key), key=lambda r: r["cubes"])
        xs, ys = [r["cubes"] for r in part], [max(r["angular_rel"], FLOOR) for r in part]
        ax.plot(xs, ys, color=color, linewidth=2, marker="o", markersize=8, markeredgecolor="white", markeredgewidth=2)
        shown = "меньше разрешения прибора" if ys[-1] <= FLOOR else ru(100 * ys[-1], 2) + " %"
        ax.annotate(f"{name}: {shown}", (xs[-1], ys[-1]), xytext=(8, 0), textcoords="offset points", va="center", fontsize=8, color=INK)
    ax.hlines(FLOOR, 45, 10000, color=MUTED, linewidth=0.8, linestyle=(0, (4, 3)))
    ax.set_xscale("log"), ax.set_yscale("log"), ax.set_xticks([64, 1000, 10000]), ax.set_xticklabels(["64", "1 000", "10 000"]), ax.minorticks_off()
    ax.set_xlim(45, 600000), ax.set_ylim(1e-6, 0.3)
    ax.set_yticks([1e-6, 1e-5, 1e-4, 1e-3, 1e-2, 1e-1]), ax.set_yticklabels(["0,0001 %", "0,001 %", "0,01 %", "0,1 %", "1 %", "10 %"])
    ax.set_xlabel("кубов в рое (логарифмическая шкала)", fontsize=8), ax.set_ylabel("уход момента импульса", fontsize=8)
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    ax.grid(color=GRID, linewidth=0.6), ax.set_axisbelow(True)
    fig.text(0.02, -0.07, "Рой кубов без тяжести и неподвижных тел, 300 кадров, 8 подшагов, частота контакта 30 Гц. Подпись — число при 10 000 кубов.\n"
             "Пунктир — разрешение прибора: уход у роя, в котором кубы не сталкиваются.", fontsize=8, color=MUTED)
    fig.suptitle("Момент импульса замкнутой системы: кто его сохраняет", x=0.02, y=1.02, ha="left", fontweight="bold")
    save(fig, "verification-angular")


if __name__ == "__main__":
    angular()
