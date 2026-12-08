#!/usr/bin/env python3
"""Рисунок отчёта docs/reports/tidy-2026-12-08.md: абляции правок скорости массового режима на процессоре.

Числа — строка prediction_check абляций в docs/reports/data/gpu-scattered-heap-2026-12-06.jsonl: отношение «сборка без правки /
сборка как есть» внутри круга, среднее и полуширина 95 % интервала Стьюдента по 5 кругам. Запуск переписывает
docs/reports/figures/tidy-ablations.svg; --png кладёт рядом png. Оформление — status_figures.py.
"""
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from status_figures import BETTER, INK, MUTED, WAS, WORSE, frame, plt, ru, save

DATA = Path(__file__).resolve().parents[2] / "docs/reports/data/gpu-scattered-heap-2026-12-06.jsonl"
BUILDS = (("axis", "память разделяющей оси"), ("local", "тело A пары без поворота"), ("strip8", "восемь записей ячейки разом"),
          ("head", "раскладка по файлам\n(прежняя сборка / новая)"))
LAYOUTS = (("fly_20000_t1", "20 000 кубов, 1 поток", BETTER), ("fly_20000_t12", "20 000 кубов, 12 потоков", WORSE),
           ("fly_100000_t12", "100 000 кубов, 12 потоков", WAS))


def ablations():
    """Последняя строка проверки абляций: раскладка → сборка → [среднее отношение, полуширина]."""
    rows = [json.loads(line) for line in DATA.read_text(encoding="utf-8").splitlines() if line.strip()]
    return [row for row in rows if row.get("kind") == "prediction_check" and row.get("of", "").startswith("абляции трёх правок")][-1]


def verdict(row, build):
    """Правило абляций: интервал «без правки / с правкой» выше 1 хотя бы в одной раскладке и нигде не ниже."""
    above = sum(row[layout][build][0] - row[layout][build][1] > 1 for layout, _, _ in LAYOUTS)
    below = sum(row[layout][build][0] + row[layout][build][1] < 1 for layout, _, _ in LAYOUTS)
    return f"ниже 1 в {below} из {len(LAYOUTS)}" if below else f"выше шума в {above} из {len(LAYOUTS)}" if above else "в шуме"


def draw(row):
    fig, ax = plt.subplots(figsize=(8.4, 4.6))
    for y, (build, _) in enumerate(BUILDS):
        for shift, (layout, label, color) in zip((-0.24, 0.0, 0.24), LAYOUTS):
            mean, half = row[layout][build]
            ax.errorbar(100 * (mean - 1), y + shift, xerr=100 * half, fmt="o", color=color, markersize=5, elinewidth=2, capsize=0, label=label if y == 0 else None)
        ax.annotate(verdict(row, build), (4.3, y), va="center", fontsize=8, color=MUTED)
    ax.axvline(0, color=INK, linewidth=1)
    ax.set_yticks(range(len(BUILDS)), [label for _, label in BUILDS]), ax.invert_yaxis()
    ax.set_xlim(-2.5, 6.2), ax.set_xlabel("на сколько дольше кадр без правки, % (95 % интервал Стьюдента, 5 кругов)")
    ax.legend(frameon=False, loc="upper center", bbox_to_anchor=(0.45, -0.14), ncol=3, fontsize=8)
    ax.set_title("Абляции: правка остаётся, если интервал правее нуля хотя бы в одной раскладке", loc="left")
    frame(ax), save(fig, "tidy-ablations")


if __name__ == "__main__":
    found = ablations()
    draw(found)
    for build, label in BUILDS:
        cells = " | ".join(f"{'+' if found[layout][build][0] >= 1 else '−'}{ru(abs(100 * (found[layout][build][0] - 1)), 2)} ± {ru(100 * found[layout][build][1], 2)} %"
                           for layout, _, _ in LAYOUTS)
        print(f"| {label.splitlines()[0]} | {cells} | {verdict(found, build)} |")
