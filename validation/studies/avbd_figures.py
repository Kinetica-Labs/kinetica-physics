#!/usr/bin/env python3
"""Рисунки отчёта docs/reports/gpu-avbd-roadmap-2026-11-26.md: решатель AVBD на CPU (прибор gpu-block, double) в вариантах H123–H126.

Числа — строки docs/reports/data/gpu-avbd-*-2026-11-26.jsonl, их пишет validation/studies/gpu_avbd.ps1 на свободной машине.
Запуск без ключей переписывает docs/reports/figures/gpu-avbd-*.svg; --png кладёт рядом png. Оформление и цвета —
status_figures.py (пара синий — оранжевый проверена validate_palette.js на светлой подложке).
"""
import json
import sys
from pathlib import Path

from matplotlib.patches import Patch

sys.path.insert(0, str(Path(__file__).resolve().parent))
from status_figures import BETTER, GRID, INK, MUTED, WAS, WORSE, frame, plt, ru, save

DATA = Path(__file__).resolve().parents[2] / "docs/reports/data"
CHECKS = DATA / "gpu-avbd-checks-2026-11-26.jsonl"
SERIES = DATA / "gpu-avbd-series-2026-11-26.jsonl"
STEP = 1 / 60  # с: кадр прибора


def rows(path):
    return [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines() if line.strip()]


def values(check):
    """Подпись варианта -> (значение, прошла ли проверка) для проверки check, в порядке вариантов."""
    out = {}
    for row in rows(CHECKS):
        if row["check"] == check:
            out[row["label"]] = (row["value"], row["ok"])
    return out


def family(label):
    return BETTER if label.startswith("по всем телам") else WORSE


def variants():
    """Тонна и колонна из 100 по всем вариантам: две панели, одна ось у каждой, логарифм — разброс в шесть порядков. Галочка —
    перекрытие не больше 1 мм (у колонны из 100 в приборе допуска нет: это риск, а не проверка H123)."""
    panels = [("heavy_overlap_mm", "тонна на пяти кубах по 1 кг: перекрытие, мм"), ("column100_overlap_mm", "колонна из 100: перекрытие, мм")]
    labels = list(values(panels[0][0]))
    fig, axes = plt.subplots(1, 2, figsize=(10.4, 4.2), sharey=True, gridspec_kw={"wspace": 0.08})
    for ax, (check, title) in zip(axes, panels):
        data = values(check)
        for y, label in enumerate(labels):
            value, ok = data[label][0], data[label][0] <= 1
            shown = max(value, 1e-3)
            ax.barh(y, shown, height=0.62, color=family(label), edgecolor="white", linewidth=2)
            ax.annotate(f"{ru(value, 2) if value >= 0.01 else '0'}  {'✓' if ok else '✗'}", (shown, y), xytext=(4, 0), textcoords="offset points",
                        va="center", fontsize=8, color=INK)
        ax.axvline(1, color=MUTED, linewidth=1, linestyle="--")
        ax.text(1, len(labels) - 0.35, " допуск 1 мм", color=MUTED, fontsize=7.5, va="bottom")
        ax.set_xscale("log"), ax.set_xlim(1e-3, 3e3), ax.set_title(title, loc="left", fontsize=9)
        ax.grid(axis="x", color=GRID, linewidth=0.8), frame(ax)
    axes[0].set_yticks(range(len(labels))), axes[0].set_yticklabels(labels, fontsize=8), axes[0].invert_yaxis()
    axes[0].legend(handles=[Patch(color=WORSE, label="шаг по телам (Гаусс — Зейдель, как в статье)"), Patch(color=BETTER, label="шаг по всем телам (одна матрица)")],
                   frameon=False, fontsize=8, loc="upper center", bbox_to_anchor=(1.0, -0.1), ncol=2)
    fig.suptitle("Что держит тяжёлый груз и высокую колонну", x=0.02, ha="left", fontweight="bold")
    save(fig, "gpu-avbd-variants")


def series():
    """Высота верхнего тела по времени: тонна и колонна из 100, три варианта, точный ответ — пунктир."""
    data = rows(SERIES)
    shown = [("по телам (A1)", WORSE), ("по всем телам", WAS), ("по всем телам, ℓ = 0,5 мм", BETTER)]
    panels = [("heavy", "центр тонны, м", 0.55), ("column100", "центр верхнего куба колонны из 100, м", 9.95)]
    fig, axes = plt.subplots(1, 2, figsize=(10.4, 3.8), gridspec_kw={"wspace": 0.22})
    for ax, (scene, title, exact) in zip(axes, panels):
        for label, color in shown:
            points = [r for r in data if r["scene"] == scene and r["label"] == label]
            ax.plot([r["frame"] * STEP for r in points], [r["top_m"] for r in points], "-", color=color, linewidth=2, label=label)
        ax.axhline(exact, color=MUTED, linewidth=1, linestyle="--")
        ax.text(0, exact, " точный ответ", color=MUTED, fontsize=7.5, va="bottom")
        ax.set_xlabel("время, с", fontsize=8), ax.set_title(title, loc="left", fontsize=9)
        ax.grid(axis="y", color=GRID, linewidth=0.8), frame(ax)
    axes[1].set_ylim(6.5, 12.5)
    axes[0].legend(frameon=False, fontsize=8, loc="lower right")
    fig.suptitle("Груз и колонна по кадрам: шаг по телам проседает, одна матрица с жёсткостью по нагрузке стоит", x=0.02, ha="left", fontweight="bold")
    save(fig, "gpu-avbd-series")


def slack():
    """Окно ℓ: тонна держится при ℓ ≤ 0,5 мм, трение пропадает при 0,1 мм — две панели по ℓ."""
    points = [("по всем телам, ℓ = 1 мм", 1.0), ("по всем телам, ℓ = 0,5 мм", 0.5), ("по всем телам, ℓ = 0,2 мм", 0.2), ("по всем телам, ℓ = 0,1 мм", 0.1)]
    heavy, slide = values("heavy_overlap_mm"), values("incline_slide_acceleration")
    exact = 9.81 * (0.5 - 0.5 * 3 ** 0.5 / 2)
    fig, axes = plt.subplots(1, 2, figsize=(10.4, 3.6), gridspec_kw={"wspace": 0.25})
    xs = [x for _, x in points]
    axes[0].plot(xs, [heavy[label][0] for label, _ in points], "-o", color=BETTER, linewidth=2, markersize=8, markeredgecolor="white", markeredgewidth=2)
    axes[0].axhline(1, color=MUTED, linewidth=1, linestyle="--")
    axes[0].text(0.02, 1, "допуск 1 мм", color=MUTED, fontsize=7.5, va="bottom", transform=axes[0].get_yaxis_transform())
    axes[0].set_ylim(0, 1.8), axes[0].set_title("тонна на лёгких кубах: перекрытие, мм", loc="left", fontsize=9)
    axes[1].axhspan(exact * 0.97, exact * 1.03, color=MUTED, alpha=0.25, zorder=0)
    axes[1].plot(xs, [slide[label][0] for label, _ in points], "-o", color=BETTER, linewidth=2, markersize=8, markeredgecolor="white", markeredgewidth=2)
    axes[1].text(0.02, exact * 1.03 + 0.05, "точное 0,657 ± 3 %", color=MUTED, fontsize=7.5, va="bottom", transform=axes[1].get_yaxis_transform())
    axes[1].text(0.1, slide[points[-1][0]][0], " трение пропало", color=INK, fontsize=8, va="center", ha="right")
    axes[1].set_ylim(0, 4.3), axes[1].set_title("наклон 30°, μ 0,5: ускорение, м/с²", loc="left", fontsize=9)
    for ax in axes:
        ax.set_xscale("log"), ax.set_xticks(xs), ax.set_xticklabels([ru(x, 1) for x in xs]), ax.invert_xaxis()
        ax.set_xlabel("ℓ, мм — k ≥ |λ| / ℓ", fontsize=8), ax.axvspan(0.5, 0.2, color=GRID, alpha=0.5, zorder=0)
        ax.grid(axis="y", color=GRID, linewidth=0.8), frame(ax)
    fig.suptitle("Окно жёсткости по нагрузке: 0,2–0,5 мм (взято 0,5)", x=0.02, ha="left", fontweight="bold")
    save(fig, "gpu-avbd-slack")


if __name__ == "__main__":
    variants(), series(), slack()
