#!/usr/bin/env python3
"""Рисунок отчёта docs/reports/gpu-tall-columns-2026-11-28.md: какой высоты столбик кубов держит каждый движок и за сколько.

Числа — docs/reports/data/gpu-columns-2026-11-28.jsonl (программы compare-gpu, compare-box3d, compare-ours с ключами RAIN,
RAIN_LAYERS, RAIN_GAP_MM=1, TRACE; стенд). Запуск без ключей переписывает docs/reports/figures/gpu-columns-*.svg; --png кладёт
рядом png. Оформление — status_figures.py.
"""
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from status_figures import BETTER, GRID, INK, MUTED, SURFACE, WAS, WORSE, plt, ru, save

DATA = Path(__file__).resolve().parents[2] / "docs/reports/data/gpu-columns-2026-11-28.jsonl"
ENGINES = (("карта, мягкий контакт,\n8 подшагов", lambda r: r["engine"] == "gpu 8x60/120", WORSE), ("карта, мягкий контакт,\n32–64 подшага", lambda r: r["engine"] in ("gpu 32x480/240", "gpu 64x960/480", "gpu 32x240/480"), WORSE),
           ("Box3D, 32 подшага,\nзастывшая площадка", lambda r: r["engine"] == "box3d 32x240", WAS), ("карта, жёсткое решение\nострова, 8 подшагов", lambda r: r["engine"].startswith("gpu 8x60/120, rigidPairs"), BETTER),
           ("наш шаг на процессоре,\nжёсткое решение без пределов", lambda r: r["engine"] == "cpu fast 8" and r.get("direct_iterations") == 0 or r["engine"] == "cpu fast 8" and r["cubes"] == 100 and "direct_rows" not in r, BETTER))


def heights():
    """По движку — столбики, которые он пробовал: стоит или упал, и время кадра у самого высокого стоящего."""
    rows = [json.loads(line) for line in DATA.read_text(encoding="utf-8").splitlines() if '"kind": "column"' in line]
    fig, ax = plt.subplots(figsize=(10.4, 4.2))
    for k, (name, chosen, color) in enumerate(ENGINES):
        part = [r for r in rows if chosen(r)]
        stands, fell = [r for r in part if r["fell_frame"] is None], [r for r in part if r["fell_frame"] is not None]
        ax.scatter([r["cubes"] for r in fell], [k] * len(fell), s=58, marker="X", color=WORSE if color != WAS else WAS, edgecolor=SURFACE, linewidth=1.2, zorder=3)
        ax.scatter([r["cubes"] for r in stands], [k] * len(stands), s=58, color=color, edgecolor=SURFACE, linewidth=1.2, zorder=3)
        if stands:
            best = max(stands, key=lambda r: r["cubes"])
            ax.annotate(f"{best['cubes']} кубов: наклон {ru(best['tilt_end_deg'], 3)}°, {ru(best['frame_ms'], 1)} мс на кадр", (best["cubes"], k), xytext=(0, 9), textcoords="offset points", ha="center", fontsize=7.5, color=INK)
    ax.scatter([], [], s=58, color=INK, label="стоит 5–10 с"), ax.scatter([], [], s=58, marker="X", color=INK, label="упал")
    ax.set_xscale("log"), ax.set_xticks([10, 20, 40, 100, 200, 400, 1200]), ax.set_xticklabels(["10", "20", "40", "100", "200", "400", "1 200"]), ax.minorticks_off(), ax.set_xlim(9, 2400)
    ax.set_yticks(range(len(ENGINES))), ax.set_yticklabels([name for name, _, _ in ENGINES], fontsize=8), ax.invert_yaxis(), ax.set_ylim(len(ENGINES) - 0.5, -0.7)
    ax.set_xlabel("кубов в столбике (логарифмическая шкала)", fontsize=8), ax.legend(frameon=False, fontsize=8, loc="upper right")
    for side in ("top", "right", "left"):
        ax.spines[side].set_visible(False)
    ax.tick_params(axis="y", length=0), ax.grid(axis="x", color=GRID, linewidth=0.6), ax.set_axisbelow(True)
    fig.text(0.02, -0.08, "Столбик кубов с ребром 10 см, между кубами зазор 1 мм, 60 кадров в секунду. Подпись — у самого высокого стоящего столбика движка.\n"
             "Box3D держит столбик, не пересчитывая площадку контакта, пока тела сдвинулись меньше 5 см: без этого он падает кадр в кадр с мягким контактом карты.", fontsize=8, color=MUTED)
    fig.suptitle("Высокий столбик: что держит мягкий контакт и что — жёсткое решение острова", x=0.02, y=1.03, ha="left", fontweight="bold")
    save(fig, "gpu-columns-heights")


if __name__ == "__main__":
    heights()
