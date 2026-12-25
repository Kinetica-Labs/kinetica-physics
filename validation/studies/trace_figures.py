#!/usr/bin/env python3
"""Рисунок следа сцены: отход каждого шага от точного по кадрам — уход центра, мм, и угол поворота, градусы, наибольшие по телам.

    python3 validation/studies/trace_figures.py след.jsonl рисунок.png

След пишет окно без экрана: viewer --scene N --trace след.jsonl [--frames N] (viewer/SceneTrace.cpp). Линия массового режима на
карте ложится на линию процессора, если они бит в бит; ось — логарифмическая, ноль рисуется у нижнего края.
"""
import json
import sys
from collections import defaultdict

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

SURFACE, INK, MUTED, GRID = "#fcfcfb", "#0b0b0b", "#52514e", "#e4e3df"
COLORS = {"на пружинах": "#2a78d6", "в реальном времени": "#eb6834", "массовый ЦП": "#1f9e74", "массовый карта": "#8a4fd0"}
FLOOR_MM, FLOOR_DEG = 1e-6, 1e-6  # ноль на логарифмической оси
plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 9, "text.color": INK, "axes.labelcolor": MUTED, "axes.edgecolor": GRID,
                     "xtick.color": MUTED, "ytick.color": INK, "figure.facecolor": SURFACE, "axes.facecolor": SURFACE,
                     "savefig.facecolor": SURFACE, "axes.titleweight": "bold", "axes.titlelocation": "left"})


def poses(path):
    """Шаг → (время кадров, массив кадр × тело × 7)."""
    rows = defaultdict(list)
    with open(path, encoding="utf-8") as lines:
        for line in lines:
            row = json.loads(line)
            rows[row["way"]].append((row["time"], row["bodies"]))
    return {way: (np.array([t for t, _ in frames]), np.array([b for _, b in frames])) for way, frames in rows.items()}


def gaps(reference, other):
    """Наибольший по телам уход центра, мм, и угол поворота a⁻¹ b, градусы: 2 atan2(|v|, |w|)."""
    centre = np.linalg.norm(reference[..., :3] - other[..., :3], axis=-1).max(axis=-1) * 1000
    p, q = reference[..., 3:], other[..., 3:]
    w = np.abs((p * q).sum(axis=-1))
    v = p[..., :1] * q[..., 1:] - q[..., :1] * p[..., 1:] - np.cross(p[..., 1:], q[..., 1:])
    angle = np.degrees(2 * np.arctan2(np.linalg.norm(v, axis=-1), w)).max(axis=-1)
    return centre, angle


def main(path, out):
    runs = poses(path)
    time, exact = runs["точный"]
    figure, (top, bottom) = plt.subplots(2, 1, figsize=(8, 6), sharex=True)
    for way, color in COLORS.items():
        if way not in runs:
            continue
        centre, angle = gaps(exact, runs[way][1])
        dashed = "--" if way == "массовый карта" else "-"
        top.plot(time, np.maximum(centre, FLOOR_MM), dashed, color=color, linewidth=2, label=way)
        bottom.plot(time, np.maximum(angle, FLOOR_DEG), dashed, color=color, linewidth=2, label=way)
    top.set_title("Уход центра от точного шага, мм (наибольший по телам)")
    bottom.set_title("Угол поворота против точного шага, градусы (наибольший по телам)")
    for axis in (top, bottom):
        axis.set_yscale("log")
        axis.grid(True, color=GRID, linewidth=0.6)
        axis.legend(frameon=False, loc="lower right")
    bottom.set_xlabel("время, с")
    figure.tight_layout()
    figure.savefig(out, dpi=130)


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
