"""Рисунок к docs/reports/project-anatomy-2026-12-21.md: гипотезы журнала попыток по неделям — принятые, отклонённые,
остальные (прогноз до прогона, открытые, разборы). Вердикт определяется по словам поля verdict, поэтому это грубая
сортировка: строка «прогноз» и строка с итогом той же гипотезы — две строки.

    python3 validation/studies/anatomy_figures.py [attempts.jsonl] [рисунок.png]
"""
import datetime
import json
import re
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

REJECTED = re.compile(r"отклон|reject|откат|не принят|убран|хуже")
ACCEPTED = re.compile(r"принят|accept|остаётся|оставлен|внесён|вошл|в коде|закрыт")
KINDS = (("принята", "#2a78d6"), ("отклонена", "#d64550"), ("прогноз, открыта, разбор", "#b0b4ba"))


def kind(row):
    verdict = (str(row.get("verdict", "")) + " " + str(row.get("status", ""))).lower()
    return 1 if REJECTED.search(verdict) else 0 if ACCEPTED.search(verdict) else 2


def weekly(path):
    counts = {}
    for line in open(path, encoding="utf-8"):
        try:
            row = json.loads(line)
            day = datetime.date.fromisoformat(str(row.get("date", ""))[:10])
        except ValueError:
            continue
        monday = day - datetime.timedelta(days=day.weekday())
        counts.setdefault(monday, [0, 0, 0])[kind(row)] += 1
    return sorted(counts.items())


def draw(weeks, out):
    figure, axes = plt.subplots(figsize=(9, 4.2), dpi=130)
    labels = [monday.strftime("%d.%m") for monday, _ in weeks]
    bottom = [0] * len(weeks)
    for index, (name, color) in enumerate(KINDS):
        heights = [counts[index] for _, counts in weeks]
        axes.bar(labels, heights, bottom=bottom, color=color, label=name, width=0.7, edgecolor="white", linewidth=2)
        bottom = [b + h for b, h in zip(bottom, heights)]
    for x, total in enumerate(bottom):
        axes.text(x, total + 3, str(total), ha="center", fontsize=9, color="#333333")
    dated = sum(sum(counts) for _, counts in weeks)
    axes.set_title(f"Журнал попыток по неделям (подпись — понедельник): {dated} строк с датой", fontsize=11)
    axes.set_ylabel("строк журнала")
    axes.spines[["top", "right"]].set_visible(False)
    axes.grid(axis="y", color="#e6e6e6")
    axes.set_axisbelow(True)
    axes.legend(frameon=False, loc="upper left")
    figure.tight_layout()
    figure.savefig(out)


if __name__ == "__main__":
    source = sys.argv[1] if len(sys.argv) > 1 else "validation/attempts.jsonl"
    target = sys.argv[2] if len(sys.argv) > 2 else "docs/reports/figures/project-anatomy-2026-12-21.png"
    found = weekly(source)
    for monday, counts in found:
        print(monday, counts)
    draw(found, target)
