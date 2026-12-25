#!/usr/bin/env python3
"""Рисунок отчёта docs/reports/gpu-joints-2026-12-05.md: сочленения на карте против Box3D — ошибка и цена

Числа — docs/reports/data/gpu-joints-2026-12-05.jsonl: разрыв сочленений на трёх сценах табло (joint_baseline у Box3D,
gpu_joints_first_run у карты) и на цепях (chains_summary), время кадра цепей от числа звеньев. Запуск без ключей переписывает
docs/reports/figures/gpu-joints.svg. Оформление — status_figures.py.
"""
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from status_figures import BETTER, INK, MUTED, frame, plt, ru, save

DATA = Path(__file__).resolve().parents[2] / "docs/reports/data/gpu-joints-2026-12-05.jsonl"
ENGINES = (("gpu", "наша карта", BETTER, "o"), ("box3d", "Box3D", INK, "s"))
SCENES = (("chains", "цепи, 100 000 звеньев"), ("pendulum120", "маятник 120°"), ("beam6", "балка из 6 сваренных брусков"), ("chain100", "цепь, груз 100 : 1"))


def gaps(rows, chains):
    """Разрыв сочленений по сценам: {сцена: (карта, Box3D)}, мм."""
    box3d = {r["scene"]: r["gap_mm"] for r in rows if r["kind"] == "joint_baseline" and r["engine"].startswith("box3d")}
    gpu = {r["scene"]: r["gap_mm"] for first in rows if first["kind"] == "gpu_joints_first_run" for r in first["rows"]}
    return {**{key: (gpu[key], box3d[key]) for key in gpu}, "chains": (chains[-1]["gpu_gap_median_mm"], chains[-1]["box3d_gap_median_mm"])}


def errorPanel(ax, gap):
    """Разрыв — точками на общей логарифмической оси: у каждой сцены две точки, они сливаются."""
    for row, (key, label) in enumerate(SCENES):
        for (engine, name, color, marker), value, size in zip(ENGINES, gap[key], (9, 5)):
            ax.plot(value, row, marker=marker, markersize=size, color=color, markeredgecolor="white", linestyle="none", label=name if row == 0 else None)
        ax.annotate(f"{ru(gap[key][0], 2)} и {ru(gap[key][1], 2)} мм", (max(gap[key]), row), textcoords="offset points", xytext=(10, -3), fontsize=8, color=MUTED)
    ax.set_yticks(range(len(SCENES)), [label for _, label in SCENES], fontsize=8), ax.set_ylim(-0.6, len(SCENES) - 0.4)
    ax.set_xscale("log"), ax.set_xlim(0.1, 1000), ax.set_xlabel("разрыв сочленения, мм (логарифмическая ось)", fontsize=8)
    ax.set_title("Ошибка: на сколько расходятся соединённые точки", loc="left", fontsize=9), frame(ax)
    ax.legend(fontsize=8, frameon=False, loc="lower right")


def costPanel(ax, chains):
    """Время кадра цепей от числа звеньев; у точек Box3D — во сколько раз карта быстрее."""
    for engine, label, color, marker in ENGINES:
        ax.plot([r["bodies"] for r in chains], [r[f"{engine}_ms"] for r in chains], color=color, marker=marker, markersize=6, linewidth=2, markeredgecolor="white",
                label=label + (", 12 потоков" if engine == "box3d" else ""))
    for r in chains[2:]:
        ax.annotate(f"в {ru(r['box3d_over_gpu'], 1)} раза", (r["bodies"], r["box3d_ms"]), textcoords="offset points", xytext=(-8, 4), ha="right", fontsize=8, color=MUTED)
    ax.set_xscale("log"), ax.set_yscale("log"), ax.set_xlabel("звеньев в сцене (логарифмическая ось)", fontsize=8)
    ax.set_title("Цена: время кадра цепей, мс (логарифмическая ось)", loc="left", fontsize=9), frame(ax)
    ax.legend(fontsize=8, frameon=False, loc="upper left")


def joints():
    rows = [json.loads(line) for line in DATA.read_text(encoding="utf-8").splitlines()]
    chains = sorted((r for r in rows if r["kind"] == "chains_summary"), key=lambda r: r["bodies"])
    fig, (error, cost) = plt.subplots(1, 2, figsize=(10.8, 3.9), gridspec_kw={"wspace": 0.42})
    errorPanel(error, gaps(rows, chains)), costPanel(cost, chains)
    fig.suptitle("Сочленения на карте: ошибка как у Box3D, на больших сценах — быстрее", x=0.02, y=1.02, ha="left", fontweight="bold")
    save(fig, "gpu-joints")


if __name__ == "__main__":
    joints()
