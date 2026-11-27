#!/usr/bin/env python3
"""Рисунки отчёта docs/reports/gpu-wide-frame-2026-11-27.md: время кадра от числа тел у карты и у Box3D в логарифмической шкале,
простой карты по причинам, опыт H139 (пары одной пары тел — разом) и куча кубов против частоты контакта.

Числа — строки docs/reports/data/gpu-wide-frame-2026-11-27.jsonl (сравнительные программы compare-gpu и compare-box3d, прибор
validation/gpu_profile.py, прибор gpu-cubes; стенд, карта свободна). Запуск без ключей переписывает
docs/reports/figures/gpu-wide-*.svg; --png кладёт рядом png. Оформление и цвета — status_figures.py.
"""
import json
import statistics
import sys
from pathlib import Path

from matplotlib.patches import Patch

sys.path.insert(0, str(Path(__file__).resolve().parent))
from status_figures import BETTER, GRID, INK, MUTED, WAS, WORSE, frame, plt, ru, save

DATA = Path(__file__).resolve().parents[2] / "docs/reports/data/gpu-wide-frame-2026-11-27.jsonl"
FRAME_60, FRAME_30 = 1000 / 60, 1000 / 30  # мс на кадр при 60 и 30 кадрах в секунду


def rows(kind):
    return [r for r in map(json.loads, DATA.read_text(encoding="utf-8").splitlines()) if r["kind"] == kind]


def headline(fig, text):
    fig.suptitle(text, x=0.02, y=1.06, ha="left", fontweight="bold")


def line_fit(xs, ys):
    """Наименьшие квадраты T = T₀ + t · N в относительных отклонениях (вес 1 / T²): точки малых сцен не тонут в больших."""
    w = [1 / y ** 2 for y in ys]
    sw, sx, sy = sum(w), sum(wi * x for wi, x in zip(w, xs)), sum(wi * y for wi, y in zip(w, ys))
    sxx, sxy = sum(wi * x * x for wi, x in zip(w, xs)), sum(wi * x * y for wi, x, y in zip(w, xs, ys))
    slope = (sw * sxy - sx * sy) / (sw * sxx - sx * sx)
    return (sy - slope * sx) / sw, slope


def scaling():
    """Время кадра от числа тел: обе оси логарифмические, рядом — модель карты T₀ + t·N, пороги 60 и 30 кадров/с, точка равенства."""
    data = rows("scaling")
    fig, axes = plt.subplots(1, 2, figsize=(10.4, 4.2), gridspec_kw={"wspace": 0.22})
    for ax, scene, title in ((axes[0], "rain", "кубы"), (axes[1], "shapes", "сложные тела (табурет, ёж, уголок, тор)")):
        part = sorted((r for r in data if r["scene"] == scene), key=lambda r: r["bodies"])
        n, card, box = [r["bodies"] for r in part], [statistics.mean(r["card_ms"]) for r in part], [statistics.mean(r["box3d_ms"]) for r in part]
        floor, slope = line_fit(n, card)
        grid = [n[0] * (n[-1] / n[0]) ** (k / 60) for k in range(61)]
        ax.plot(grid, [floor + slope * x for x in grid], color=BETTER, linewidth=1, linestyle=(0, (4, 3)), alpha=0.7)
        ax.plot(n, box, "o-", color=WAS, linewidth=2, markersize=5, label="Box3D, 12 потоков"), ax.plot(n, card, "o-", color=BETTER, linewidth=2, markersize=5, label="карта")
        for level, label in ((FRAME_60, "60 кадров/с"), (FRAME_30, "30 кадров/с")):
            ax.axhline(level, color=GRID, linewidth=1.5, zorder=0), ax.annotate(label, (n[0], level), xytext=(2, 3), textcoords="offset points", fontsize=7.5, color=MUTED)
        ax.annotate(f"карта ≈ {ru(floor, 1)} мс + {ru(1000 * slope, 2)} мкс × N", (n[0], 110), xytext=(2, 0), textcoords="offset points", fontsize=8, color=BETTER)
        for x, c, b in zip(n, card, box):
            ratio = b / c
            label = "наравне" if abs(ratio - 1) < 0.07 else f"×{ru(ratio, 1)}" if ratio > 1 else f"÷{ru(1 / ratio, 1)}"
            ax.annotate(label, (x, max(c, b)), xytext=(0, 6), textcoords="offset points", ha="center", fontsize=7.5, color=INK if ratio >= 0.93 else WORSE)
        even = next(x for x, c, b in zip(n, card, box) if c <= 1.07 * b)  # первая сцена, где карта не медленнее
        ax.axvspan(n[0] / 1.5, even, color=WAS, alpha=0.10, linewidth=0), ax.axvspan(even, n[-1] * 1.5, color=BETTER, alpha=0.07, linewidth=0)
        ax.annotate("здесь быстрее Box3D", (n[0], 0.24), xytext=(2, 0), textcoords="offset points", fontsize=8, color=MUTED)
        ax.annotate("здесь быстрее карта", (n[-1], 0.24), xytext=(-2, 0), textcoords="offset points", ha="right", fontsize=8, color=BETTER)
        ax.set_xscale("log"), ax.set_yscale("log"), ax.set_xticks(n), ax.set_xticklabels([ru(x, 0) for x in n], fontsize=7.5, rotation=30)
        ax.set_xlim(n[0] / 1.5, n[-1] * 1.5)
        ticks = [0.3, 1, 3, 10, 30, 100]
        ax.set_yticks(ticks), ax.set_yticklabels([ru(t, 1) for t in ticks]), ax.set_ylim(0.2, 200), ax.minorticks_off()
        ax.set_xlabel("тел в сцене (логарифмическая шкала)", fontsize=8), ax.set_title(title, fontsize=9), ax.grid(color=GRID, linewidth=0.6)
        for side in ("top", "right"):
            ax.spines[side].set_visible(False)
    axes[0].set_ylabel("мс на кадр — ниже значит быстрее\n(логарифмическая шкала)", fontsize=8), axes[0].legend(frameon=False, fontsize=8, loc="center right")
    fig.text(0.02, -0.06, "Над точками — во сколько раз карта быстрее (×) или медленнее (÷) Box3D. 8 подшагов, частота контакта 60 Гц у обоих, 180 кадров, два прогона.",
             fontsize=8, color=MUTED)
    headline(fig, "У карты и процессора разные законы: постоянная часть плюс малый наклон против роста с числом тел")
    save(fig, "gpu-wide-scaling")


def idle():
    """Кадр карты: работа и простой по причинам."""
    data = rows("idle")
    parts = [("карта считает", "busy_ms", BETTER), ("ждёт после чтения процессором", "after_reads_ms", WORSE), ("ждёт следующего запуска", "between_launches_ms", "#eda100"),
             ("между кадрами", "between_frames_ms", GRID)]
    fig, ax = plt.subplots(figsize=(10.4, 2.8))
    for y, r in enumerate(data):
        start = 0.0
        for _, key, color in parts:
            share = 100 * r[key] / r["frame_ms"]
            ax.barh(y, share, left=start, height=0.56, color=color, edgecolor="white", linewidth=2)
            start += share
        waiting = r["frame_ms"] - r["busy_ms"]
        ax.annotate(f"простой {ru(waiting, 1)} мс из {ru(r['frame_ms'], 1)}: запусков {r['launches']}, чтений {r['reads']}", (100, y), xytext=(6, 0), textcoords="offset points",
                    va="center", fontsize=8, color=INK)
    names = [("кубы " if r["scene"] == "rain" else "сложные тела ") + ru(r["bodies"], 0) for r in data]
    ax.set_yticks(range(len(data))), ax.set_yticklabels(names, fontsize=8.5), ax.invert_yaxis(), ax.set_xlim(0, 150), ax.set_xticks([0, 25, 50, 75, 100])
    ax.set_xlabel("доля времени кадра, %", fontsize=8), frame(ax)
    ax.legend(handles=[Patch(color=c, label=n) for n, _, c in parts], frameon=False, fontsize=8, ncol=4, loc="upper center", bbox_to_anchor=(0.4, -0.25))
    headline(fig, "Простой карты — 1,6–2,3 мс на кадр при любой сцене: её держит процессор, а не память")
    save(fig, "gpu-wide-idle")


def variants():
    """Опыт H139: качество при посадке против времени кадра у вариантов решения пар одной пары тел."""
    data = rows("h139_variant")
    fig, ax = plt.subplots(figsize=(10.4, 3.6))
    for r in data:
        x, y = statistics.mean(r["frame_ms_1980_2060"]), statistics.median(r["deep_points_landing"])
        chosen, old = r["variant"].startswith("разом + приём"), r["variant"].startswith("было")
        ax.scatter([x], [y], s=70 if chosen else 46, color=BETTER if chosen else WAS if old else WORSE, edgecolor="white", linewidth=1.5, zorder=3)
        left = r["variant"].startswith("разом, доля ×2")
        ax.annotate(r["variant"] + (" — принят" if chosen else ""), (x, y), xytext=(-8, -12) if left else (8, -3), textcoords="offset points", ha="right" if left else "left",
                    fontsize=8, color=INK, fontweight="bold" if chosen else "normal")
    ax.set_xlabel("мс на кадр, 2 000 сложных тел (среднее по 300 кадрам)", fontsize=8), ax.set_ylabel("точек глубже 5 мм за кадр\nпри посадке, медиана 6 сцен", fontsize=8)
    ax.set_xlim(6.8, 12.5), ax.set_ylim(20, 50), ax.grid(color=GRID, linewidth=0.8)
    ax.annotate("лучше — влево и вниз", (6.9, 21), fontsize=8, color=MUTED)
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    headline(fig, "Просто сложить ответы пар нельзя: качество удара возвращает только приём по очереди (H139)")
    save(fig, "gpu-wide-variants")


def stiffness():
    """Куча из 100 000 кубов против частоты контакта: ушедшие вбок кубы и время кадра."""
    data = rows("contact_hz")
    fig, axes = plt.subplots(1, 2, figsize=(10.4, 2.6), gridspec_kw={"wspace": 0.3})
    for ax, key, title, scale in ((axes[0], "drifted", "кубов ушло вбок дальше 5 см, из 100 000", 1), (axes[1], "frame_ms", "мс на кадр", 1)):
        for y, r in enumerate(data):
            ax.barh(y, r[key] * scale, height=0.5, color=BETTER if r["drifted"] == 0 else WORSE)
            ax.annotate(ru(r[key], 1), (r[key], y), xytext=(5, 0), textcoords="offset points", va="center", fontsize=8, color=INK)
        ax.set_yticks(range(len(data))), ax.set_yticklabels([f"{r['contact_hz']} Гц" for r in data], fontsize=8.5), ax.invert_yaxis(), ax.set_title(title, fontsize=9), frame(ax)
        ax.set_xlim(0, 1.25 * max(r[key] for r in data))
    fig.text(0.02, -0.08, "Box3D на той же сцене при 30 Гц: ни один куб не ушёл, 80,8 мс на кадр.", fontsize=8, color=MUTED)
    headline(fig, "Наша куча кубов стоит при 60 Гц и расползается при 30–45 Гц — задача по точности")
    save(fig, "gpu-wide-stiffness")


def stability():
    """Предел высоты кучи: доля ушедших кубов у Box3D и у карты от числа слоёв при 30 и 60 Гц."""
    data = rows("stability")
    fig, axes = plt.subplots(1, 2, figsize=(10.4, 3.2), sharey=True, gridspec_kw={"wspace": 0.12})
    for ax, hz in zip(axes, ("30", "60")):
        for y, r in enumerate(data):
            for offset, key, color in ((-0.19, "box3d_pct", WAS), (0.19, "card_pct", BETTER)):
                ax.barh(y + offset, max(r[key][hz], 0.6), height=0.34, color=color)
                ax.annotate(f"{r[key][hz]} %", (r[key][hz], y + offset), xytext=(5, 0), textcoords="offset points", va="center", fontsize=8, color=INK)
        ax.set_xlim(0, 115), ax.set_xticks([0, 50, 100]), ax.set_title(f"частота контакта {hz} Гц", fontsize=9), frame(ax)
        ax.set_xlabel("кубов ушло вбок дальше 5 см, %", fontsize=8)
    axes[0].set_yticks(range(len(data))), axes[0].set_yticklabels([f"{r['layers']} слоёв" for r in data], fontsize=8.5), axes[0].invert_yaxis()
    axes[1].legend(handles=[Patch(color=WAS, label="Box3D"), Patch(color=BETTER, label="карта")], frameon=False, fontsize=8, loc="upper right")
    headline(fig, "Куча расползается, когда колонна выше предела; у Box3D предел вдвое выше нашего")
    save(fig, "gpu-wide-stability")


def load():
    """Загрузка карты: по времени, по выполненным командам и из чего складывается разница."""
    data = rows("load")
    names = [("кубы " if r["scene"] == "rain" else "сложные тела ") + ru(r["bodies"], 0) for r in data]
    panels = [("занята по времени, %\n(так показывает nvidia-smi)", "time_pct", 100, WAS), ("выдаёт команду, % тактов\n(пока занята)", "issue_pct", 100, BETTER),
              ("нитей варпа в работе\n(из 32)", "lanes", 32, BETTER), ("загружена вычислениями, %\n(произведение трёх)", "commands_pct", 100, WORSE)]
    fig, axes = plt.subplots(1, 4, figsize=(10.4, 2.9), sharey=True, gridspec_kw={"wspace": 0.2})
    for ax, (title, key, limit, color) in zip(axes, panels):
        for y, r in enumerate(data):
            ax.barh(y, limit, height=0.56, color=GRID), ax.barh(y, r[key], height=0.56, color=color)
            ax.annotate(ru(r[key], 1), (r[key], y), xytext=(5, 0), textcoords="offset points", va="center", fontsize=8.5, color=INK, fontweight="bold" if key == "commands_pct" else "normal")
        ax.set_xlim(0, limit), ax.set_xticks([0, limit]), ax.set_title(title, fontsize=8), frame(ax)
    axes[0].set_yticks(range(len(data))), axes[0].set_yticklabels(names, fontsize=8.5), axes[0].invert_yaxis()
    headline(fig, "Карта выглядит занятой, но считает на 0,5–10 % своей мощности")
    save(fig, "gpu-wide-load")


if __name__ == "__main__":
    scaling(), idle(), variants(), stiffness(), stability(), load()
