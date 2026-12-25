#!/usr/bin/env python3
"""Рисунок ведра в ведре (сцена 27): высота верхнего ведра над нижним по кадрам — точный шаг, как Box3D и массовый режим разных сборок.

    python3 validation/studies/bucket_figures.py рисунок.png данные.jsonl [метка=след.jsonl …]

След пишет окно без экрана: viewer --scene 27 --trace след.jsonl --variant k (viewer/SceneTrace.cpp). Каждый след дописывает в
данные строку на шаг: метка сборки, шаг, время кадров, высота ведра 3 над ведром 1, м; рисунок строится из данных. Проверка сцены —
0,12 ± 0,01 м в момент 4 с (examples/scenes/StandardScenes.cpp, nestedBuckets).
"""
import json
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

from trace_figures import GRID, INK, MUTED, SURFACE, poses

LOWEST, TOP, EXPECTED, TOLERANCE = 1, 3, 0.12, 0.01  # тела следа: 0 — пол, 1–3 — вёдра снизу вверх
COLORS = ["#1f9e74", "#8a4fd0", "#2a78d6", "#d64550"]


def extract(label, path, data):
    """Строки данных из следа: шаги «точный», «в реальном времени» и «массовый ЦП»."""
    runs = poses(path)
    with open(data, "a", encoding="utf-8") as out:
        for way in ("точный", "в реальном времени", "массовый ЦП"):
            time, bodies = runs[way]
            lift = bodies[:, TOP, 1] - bodies[:, LOWEST, 1]
            out.write(json.dumps({"label": label, "way": way, "time": time.round(6).tolist(), "lift": lift.round(6).tolist()}, ensure_ascii=False) + "\n")


def plot(data, out):
    rows = [json.loads(line) for line in open(data, encoding="utf-8")]
    figure, axis = plt.subplots(figsize=(8, 4.2), facecolor=SURFACE)
    axis.axhspan(EXPECTED - TOLERANCE, EXPECTED + TOLERANCE, color=GRID, label="допуск проверки сцены")
    reference = {row["way"]: row for row in rows}  # точный шаг и как Box3D одинаковы во всех сборках
    axis.plot(reference["точный"]["time"], reference["точный"]["lift"], color=INK, linewidth=2, label="точный шаг")
    axis.plot(reference["в реальном времени"]["time"], reference["в реальном времени"]["lift"], "--", color=MUTED, linewidth=1.5, label="в реальном времени")
    for row, color in zip([row for row in rows if row["way"] == "массовый ЦП"], COLORS):
        axis.plot(row["time"], row["lift"], color=color, linewidth=2, label=f"массовый режим: {row['label']}")
    axis.set_ylim(0, 0.45)
    axis.set_title("Высота ведра 3 над ведром 1, м", loc="left", fontweight="bold", color=INK)
    axis.set_xlabel("время, с", color=MUTED)
    axis.grid(True, color=GRID, linewidth=0.6)
    axis.legend(frameon=False, loc="upper right", fontsize=8)
    figure.tight_layout()
    figure.savefig(out, dpi=130)


if __name__ == "__main__":
    for pair in sys.argv[3:]:
        extract(*pair.split("=", 1), sys.argv[2])
    plot(sys.argv[2], sys.argv[1])
