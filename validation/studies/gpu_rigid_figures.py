#!/usr/bin/env python3
"""Рисунок отчёта docs/reports/gpu-rigid-repeat-2026-12-06.md: жёсткое решение островов на карте — покой и цена

Числа — docs/reports/data/gpu-rigid-repeat-2026-12-06.jsonl: скорость покоя по времени (rest_speed_run — Box3D, мягкий режим и
жёсткий до правки; rest_speed_after — после) и осадка от времени кадра на дожде 100 000 кубов при 4–32 подшагах (fair_comparison_run). Запуск без
ключей переписывает docs/reports/figures/gpu-rigid.svg. Оформление — status_figures.py.
"""
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from status_figures import BETTER, INK, MUTED, WAS, WORSE, frame, plt, save

DATA = Path(__file__).resolve().parents[2] / "docs/reports/data/gpu-rigid-repeat-2026-12-06.jsonl"
FLOOR = 5e-5  # мм/с: прибор печатает четыре знака — меньшее рисуется на этой черте


def restPanel(ax, rows):
    """Медиана скорости кубов в покое от числа кадров: твёрдый куб стоит, скорость — дрожь решателя."""
    before = next(r for r in rows if r["kind"] == "rest_speed_run")["rows"]
    after = next(r for r in rows if r["kind"] == "rest_speed_after")["rows"]
    frames = [r["frames"] for r in before]
    series = (("Box3D", [r["box3d"][0] for r in before], INK, "s"), ("карта, мягкий контакт", [r["gpu_soft"][0] for r in before], WAS, "D"),
              ("карта, жёсткий — до правки", [r["gpu_rigid"][0] for r in before], WORSE, "v"), ("карта, жёсткий — после", [r["speed_mm_s"] for r in after], BETTER, "o"))
    for label, values, color, marker in series:
        ax.plot(frames, [max(v, FLOOR) for v in values], color=color, marker=marker, markersize=6, linewidth=2, markeredgecolor="white", label=label)
    ax.axhline(FLOOR, color=MUTED, linewidth=0.8, linestyle=":")
    ax.annotate("ниже 0,0001 мм/с — предел печати прибора", (frames[0], FLOOR), textcoords="offset points", xytext=(0, 5), fontsize=8, color=MUTED)
    ax.set_xscale("log"), ax.set_yscale("log"), ax.set_xticks(frames, [str(f) for f in frames]), ax.minorticks_off()
    ax.set_xlabel("кадров от начала (60 в секунду)", fontsize=8), ax.set_title("Покой: медиана скорости кубов, мм/с", loc="left", fontsize=9), frame(ax)
    ax.legend(fontsize=8, frameon=False, loc="upper center", bbox_to_anchor=(0.5, -0.2), ncol=2)


def costPanel(ax, rows):
    """Дождь 100 000 кубов: осадка верхнего слоя от времени кадра при разном числе подшагов — лучше левее и ниже."""
    runs = next(r for r in rows if r["kind"] == "fair_comparison_run")["rows"]
    for label, key, color, marker in (("Box3D, 12 потоков", "box3d", INK, "s"), ("карта, мягкий контакт", "gpu_soft", WAS, "D"), ("карта, жёсткий", "gpu_rigid", BETTER, "o")):
        points = [r for r in runs if r["engine"] == key]
        ax.plot([r["frame_ms"] for r in points], [r["top_sink_mm"] for r in points], color=color, marker=marker, markersize=6, linewidth=2, markeredgecolor="white", label=label)
        for r in points:
            ax.annotate(str(r["substeps"]), (r["frame_ms"], r["top_sink_mm"]), textcoords="offset points", xytext=(5, 4), fontsize=8, color=MUTED)
    ax.set_xscale("log"), ax.set_yscale("log"), ax.set_xlim(10, 400), ax.set_ylim(0.001, 60), ax.set_xticks([10, 20, 50, 100, 200, 400], ["10", "20", "50", "100", "200", "400"]), ax.minorticks_off()
    ax.set_xlabel("время кадра, мс (числа у точек — подшагов в кадре)", fontsize=8)
    ax.set_title("Дождь 100 000 кубов: осадка верхнего слоя, мм", loc="left", fontsize=9), frame(ax)
    ax.legend(fontsize=8, frameon=False, loc="upper center", bbox_to_anchor=(0.5, -0.2), ncol=3)


def rigid():
    rows = [json.loads(line) for line in DATA.read_text(encoding="utf-8").splitlines()]
    fig, (rest, cost) = plt.subplots(1, 2, figsize=(10.8, 3.9), gridspec_kw={"wspace": 0.3})
    restPanel(rest, rows), costPanel(cost, rows)
    fig.suptitle("Жёсткое решение на карте: успокаивается как Box3D; точнее и быстрее его при любом числе подшагов", x=0.02, y=1.02, ha="left", fontweight="bold")
    save(fig, "gpu-rigid")


if __name__ == "__main__":
    rigid()
