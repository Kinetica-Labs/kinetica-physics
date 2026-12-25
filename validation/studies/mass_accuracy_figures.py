#!/usr/bin/env python3
"""Рисунок отчёта docs/reports/gpu-mass-accuracy-2026-12-05.md: ошибка и цена дождя кубов на карте и у Box3D

Числа — строки rain_sink_summary в docs/reports/data/gpu-mass-accuracy-2026-12-05.jsonl: осадка верхнего слоя против точного
ответа и время кадра от числа кубов. Запуск без ключей переписывает docs/reports/figures/gpu-mass-accuracy.svg. Оформление —
status_figures.py.
"""
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from status_figures import BETTER, INK, MUTED, frame, plt, ru, save

DATA = Path(__file__).resolve().parents[2] / "docs/reports/data/gpu-mass-accuracy-2026-12-05.jsonl"
ENGINES = (("gpu", "наша карта", BETTER, "o"), ("box3d", "Box3D, 12 потоков", INK, "s"))


def panel(ax, rows, key, title, unit, lift):
    """Одна мерка от числа кубов у двух движков; подписи значений — у самой правой точки, lift — их сдвиг вверх, пунктов."""
    for (engine, label, color, marker), up in zip(ENGINES, lift):
        values = [r[f"{engine}_{key}"] for r in rows]
        ax.plot([r["cubes"] for r in rows], values, color=color, marker=marker, markersize=6, linewidth=2, markeredgecolor="white", label=label)
        ax.annotate(f"{ru(values[-1], 2 if values[-1] < 10 else 0)} {unit}", (rows[-1]["cubes"], values[-1]), textcoords="offset points", xytext=(8, up), fontsize=8, color=MUTED)
    ax.set_xscale("log"), ax.set_xlim(700, 1.6e6), ax.set_xlabel("кубов в сцене (логарифмическая ось)", fontsize=8)
    ax.set_title(title, loc="left", fontsize=9), frame(ax)


def massAccuracy():
    """Слева ошибка (одна у обоих), справа цена (расходится с ростом сцены) — две мерки на двух осях, не на одной."""
    rows = sorted((r for r in map(json.loads, DATA.read_text(encoding="utf-8").splitlines()) if r["kind"] == "rain_sink_summary"), key=lambda r: r["cubes"])
    fig, (error, cost) = plt.subplots(1, 2, figsize=(10.4, 3.9), gridspec_kw={"wspace": 0.3})
    panel(error, rows, "top_sink_mm", "Ошибка: осадка верхнего слоя, мм", "мм", (5, -11))
    error.set_ylim(0, 9)
    panel(cost, rows, "ms", "Цена: время кадра, мс (логарифмическая ось)", "мс", (-3, -3))
    cost.set_yscale("log")
    for r in rows[-2:]:
        cost.annotate(f"карта быстрее в {ru(r['box3d_over_gpu'], 1)} раза", (r["cubes"], r["box3d_ms"]), textcoords="offset points", xytext=(-9, 3),
                      ha="right", fontsize=8, color=MUTED)
    error.legend(fontsize=8, frameon=False, loc="lower left")
    fig.suptitle("Дождь кубов: ошибка одна, цена разная", x=0.02, y=1.02, ha="left", fontweight="bold")
    save(fig, "gpu-mass-accuracy")


if __name__ == "__main__":
    massAccuracy()
