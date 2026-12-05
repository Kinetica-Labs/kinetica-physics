#!/usr/bin/env python3
"""Рисунок отчёта docs/reports/gpu-shock-2026-12-06.md: проход по опорам на карте — что он даёт на ударе и сколько стоит

Числа — docs/reports/data/gpu-shock-2026-12-06.jsonl: ряд посадок куба на стопку (landing_sweep) и время кадра дождя
(gpu_shock_first_run, gpu_shock_skip_run). Запуск без ключей переписывает docs/reports/figures/gpu-shock.svg. Оформление —
status_figures.py.
"""
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from status_figures import BETTER, INK, MUTED, frame, plt, ru, save

DATA = Path(__file__).resolve().parents[2] / "docs/reports/data/gpu-shock-2026-12-06.jsonl"
MODES = ((0, "без прохода", INK, "s"), (1, "с проходом по опорам", BETTER, "o"))


def landingPanel(ax, landings):
    """Наибольшее перекрытие от скорости удара; пустой значок — стопка разлетелась."""
    for shock, label, color, marker in MODES:
        rows = [r for r in landings if r["shock"] == shock]
        ax.plot([r["speed_m_s"] for r in rows], [r["overlap_max_mm"] for r in rows], color=color, linewidth=1.2, alpha=0.5)
        for fell, face in ((False, color), (True, "white")):
            part = [r for r in rows if (r["away"] > 0) == fell]
            ax.plot([r["speed_m_s"] for r in part], [r["overlap_max_mm"] for r in part], marker=marker, markersize=5, linestyle="none", color=color,
                    markerfacecolor=face, markeredgecolor=color if fell else "white", label=None if fell else label)
    ax.axvline(6.125, color=MUTED, linewidth=0.8, linestyle=":")
    ax.annotate("до 6 м/с проход\nуменьшает вход всегда", (4, 0.72), ha="center", fontsize=8, color=MUTED)
    ax.annotate("быстрее — лотерея:\nпустой значок — стопка разлетелась", (9.2, 0.72), ha="center", fontsize=8, color=MUTED)
    ax.set_yscale("log"), ax.set_ylim(0.6, 70), ax.set_xlabel("скорость удара куба о стопку, м/с", fontsize=8)
    ax.set_title("Удар: наибольшее перекрытие, мм (логарифмическая ось)", loc="left", fontsize=9), frame(ax)
    ax.legend(fontsize=8, frameon=False, loc="upper left")


def costPanel(ax, rows):
    """Время кадра дождя: без прохода, с проходом и с проходом без пропуска пустых островов."""
    first = next(r for r in rows if r["kind"] == "gpu_shock_first_run")["rain"]
    skip = next(r for r in rows if r["kind"] == "gpu_shock_skip_run")
    bars = (("проход без пропуска\n(первая версия)", sum(first[1]["frame_ms"]) / 2, MUTED), ("с проходом", sum(skip["frame_ms_on"]) / 3, BETTER),
            ("без прохода", sum(skip["frame_ms_off"]) / 3, INK))
    for row, (label, value, color) in enumerate(bars):
        ax.barh(row, value, height=0.5, color=color)
        ax.annotate(f"{ru(value, 1)} мс", (value, row), textcoords="offset points", xytext=(6, -3), fontsize=8, color=INK)
    ax.set_yticks(range(len(bars)), [label for label, _, _ in bars], fontsize=8), ax.set_xlim(0, 72)
    ax.set_xlabel("время кадра, мс", fontsize=8), ax.set_title("Цена: дождь 100 000 кубов", loc="left", fontsize=9), frame(ax)


def shock():
    rows = [json.loads(line) for line in DATA.read_text(encoding="utf-8").splitlines()]
    landings = next(r for r in rows if r["kind"] == "landing_sweep")["rows"]
    fig, (landing, cost) = plt.subplots(1, 2, figsize=(10.8, 3.9), gridspec_kw={"wspace": 0.5, "width_ratios": (1.6, 1)})
    landingPanel(landing, landings), costPanel(cost, rows)
    fig.suptitle("Проход по опорам на карте: мельче вход на умеренных ударах, хуже на быстрых, кадр дороже на 20 %", x=0.02, y=1.02, ha="left", fontweight="bold")
    save(fig, "gpu-shock")


if __name__ == "__main__":
    shock()
