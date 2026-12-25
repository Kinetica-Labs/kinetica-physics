#!/usr/bin/env python3
"""Рисунки отчёта docs/reports/gpu-code-analysis-2026-11-26.md: куда уходит кадр карты, во что упираются ядра, закон длины прохода
решателя и раскраска «длинные цепочки первыми» (H137, H138).

Числа — строки docs/reports/data/gpu-profile-2026-11-26.jsonl (прибор validation/gpu_profile.py: Nsight Systems и Nsight Compute на
чистой карте стенда) и gpu-analysis-2026-11-26.jsonl (прибор gpu-cubes: длина прохода, опыты раскраски, попеременные замеры).
Запуск без ключей переписывает docs/reports/figures/gpu-analysis-*.svg; --png кладёт рядом png. Оформление и цвета —
status_figures.py и gpu_figures.py.
"""
import json
import sys
from pathlib import Path

from matplotlib.patches import Patch

sys.path.insert(0, str(Path(__file__).resolve().parent))
from gpu_figures import STAGE_COLORS, STAGE_NAMES
from status_figures import BETTER, GRID, INK, MUTED, WAS, WORSE, frame, plt, ru, save

DATA = Path(__file__).resolve().parents[2] / "docs/reports/data"
PHASES = 24  # фаз решателя за кадр: 8 подшагов × тёплый старт, толкание, расслабление
SOLVER = ("cubeSolve", "cubeIntegrate", "cubeFrameEnd", "cubePlacePieces")
PAIRS = ("cubePair", "gridClear", "gridCount", "gridScatter", "gridSortRanges", "cubeFrameStart", "cubePieceExtent")


def headline(fig, text):
    fig.suptitle(text, x=0.02, y=1.06, ha="left", fontweight="bold")


def rows(name, kind=None):
    data = [json.loads(line) for line in (DATA / name).read_text(encoding="utf-8").splitlines() if line.strip()]
    return [r for r in data if kind is None or r.get("kind") == kind]


def stages(profile):
    """Время ядер кадра по стадиям: поиск пар, точки контакта, раскраска и острова, решатель; затем простой карты."""
    total = [0.0, 0.0, 0.0, 0.0]
    for name, kernel in profile["kernels"].items():
        stage = 3 if name.startswith(SOLVER) else 1 if name == "cubeManifolds" else 0 if name.startswith(PAIRS) else 2
        total[stage] += kernel["ms"]
    return total + [profile["frame_ms"] - profile["busy_ms"]]


def frames():
    """Кадр по стадиям до и после раскраски H138, простой карты и время Box3D на той же сцене."""
    profiles = rows("gpu-profile-2026-11-26.jsonl")
    label = lambda p: ("кубы " if not p["scene"] else "сложные тела ") + ru(int(p["command"].split()[1]), 0) + ("" if p["build"] == "H138" else " — было")
    order = sorted(profiles, key=lambda p: (not p["scene"], int(p["command"].split()[1]), p["build"] == "H138"))
    fig, ax = plt.subplots(figsize=(10.4, 3.6))
    for y, profile in enumerate(order):
        start = 0.0
        for value, color in zip(stages(profile), STAGE_COLORS + [GRID]):
            ax.barh(y, value, left=start, height=0.58, color=color, edgecolor="white", linewidth=2)
            start += value
        ax.annotate(f"{ru(start, 1)} мс, карта занята {100 * profile['busy_ms'] / profile['frame_ms']:.0f} %", (start, y), xytext=(6, 0),
                    textcoords="offset points", va="center", fontsize=8, color=INK)
        if profile.get("reference_ms") and profile["reference_ms"] < 60:
            ax.plot([profile["reference_ms"]] * 2, [y - 0.4, y + 0.4], color=INK, linewidth=2)
            ax.annotate(f"Box3D {ru(profile['reference_ms'], 1)}", (profile["reference_ms"], y - 0.4), xytext=(0, 3), textcoords="offset points", ha="center",
                        fontsize=7.5, color=MUTED)
    ax.set_yticks(range(len(order))), ax.set_yticklabels([label(p) for p in order], fontsize=8.5), ax.invert_yaxis(), ax.set_xlim(0, 60)
    ax.set_xlabel("мс на кадр (под Nsight Systems; Box3D на 10 000 тел и 100 000 кубов — 84 и 81 мс, за краем)", fontsize=8)
    ax.legend(handles=[Patch(color=c, label=n) for n, c in zip(STAGE_NAMES + ["карта простаивает"], STAGE_COLORS + [GRID])], frameon=False, fontsize=8, ncol=5,
              loc="upper center", bbox_to_anchor=(0.45, -0.2))
    frame(ax)
    headline(fig, "Куда уходит кадр: карта занята 80–96 %, обмены с процессором — не причина")
    save(fig, "gpu-analysis-frame")


def limits():
    """Что простаивает в тяжёлых ядрах: четыре мерки Nsight Compute, каждая в долях своего предела."""
    profiles = {(p["build"], p["scene"], p["command"].split()[1]): p for p in rows("gpu-profile-2026-11-26.jsonl")}
    picks = [("решатель, проход цвета\n(сложные тела)", ("6dbbda0", "shapes", "10000"), "cubeSolvePairs"), ("поиск точек\n(сложные тела)", ("H138", "shapes", "10000"), "cubeManifolds"),
             ("поиск пар\n(сложные тела)", ("H138", "shapes", "10000"), "cubePairWrite"), ("поиск точек, перенос\n(кубы)", ("H138", "", "100000"), "cubeManifolds"),
             ("острова в общей памяти\n(кубы)", ("H138", "", "100000"), "cubeSolveIslands")]
    measures = [("нитей варпа в работе\n(из 32)", lambda c: c["lanes"], 32), ("варпов на мультипроцессоре\n(из 48)", lambda c: c["warps"], 48),
                ("выдача команд\n(% тактов)", lambda c: c["issue"], 100), ("блок загрузки памяти\n(% предела)", lambda c: c["l1"], 100)]
    fig, axes = plt.subplots(1, 4, figsize=(10.4, 3.1), sharey=True, gridspec_kw={"wspace": 0.22})
    for ax, (title, value, limit) in zip(axes, measures):
        for y, (_, key, kernel) in enumerate(picks):
            v = value(profiles[key]["counters"][kernel])
            ax.barh(y, limit, height=0.56, color=GRID), ax.barh(y, v, height=0.56, color=WORSE if v < limit / 4 else BETTER if v < 0.7 * limit else INK)
            ax.annotate(ru(v, 1), (v, y), xytext=(5, 0), textcoords="offset points", va="center", fontsize=8, color=INK)
        ax.set_xlim(0, limit), ax.set_title(title, fontsize=8), ax.set_xticks([0, limit]), frame(ax)
    axes[0].set_yticks(range(len(picks))), axes[0].set_yticklabels([p[0] for p in picks], fontsize=8), axes[0].invert_yaxis()
    fig.legend(handles=[Patch(color=WORSE, label="меньше четверти предела — простаивает"), Patch(color=BETTER, label="в работе"), Patch(color=INK, label="упёрлось в предел")],
               frameon=False, fontsize=8, ncol=3, loc="lower center", bbox_to_anchor=(0.5, -0.1))
    headline(fig, "Во что упираются ядра: счётчики Nsight Compute")
    save(fig, "gpu-analysis-limits")


def law():
    """Закон длины прохода: время фазы решателя против суммы самых длинных цепочек по цветам; справа — граница и обе раскраски."""
    data = [r for r in rows("gpu-analysis-2026-11-26.jsonl", "law") if r["scene"] == "shapes"]
    fig, (left, right) = plt.subplots(1, 2, figsize=(10.4, 3.5), gridspec_kw={"wspace": 0.3, "width_ratios": [1, 1.15]})
    xs, ys = [r["chain"] for r in data], [1000 * r["passes_ms"] / PHASES for r in data]
    slope = sum(x * y for x, y in zip(xs, ys)) / sum(x * x for x in xs)
    left.plot([0, 260], [0, 260 * slope], color=GRID, linewidth=2, zorder=1)
    for coloring, color in (("по хэшу, постоянная", WAS), ("длинные первыми", BETTER)):
        part = [r for r in data if r["coloring"] == coloring]
        left.scatter([r["chain"] for r in part], [1000 * r["passes_ms"] / PHASES for r in part], s=34, color=color, edgecolor="white", linewidth=1.5, zorder=3, label=coloring)
    left.annotate(f"≈ {ru(slope, 1)} мкс на пару цепочки", (150, 150 * slope), xytext=(12, 640), textcoords="data", fontsize=8, color=MUTED,
                  arrowprops={"arrowstyle": "-", "color": GRID})
    left.set_xlabel("длина прохода: сумма самых длинных цепочек по цветам, пар", fontsize=8), left.set_ylabel("время одной фазы решателя, мкс", fontsize=8)
    left.set_xlim(0, 270), left.set_ylim(0, 900), left.legend(frameon=False, fontsize=8, loc="lower right"), left.grid(color=GRID, linewidth=0.8)
    left.set_title("время фазы = длина прохода × цена пары", fontsize=9)
    for side in ("top", "right"):
        left.spines[side].set_visible(False)
    scenes = sorted({(r["bodies"], r["layers"]) for r in data})
    for y, scene in enumerate(scenes):
        was, now = (next(r for r in data if (r["bodies"], r["layers"]) == scene and r["coloring"] == c) for c in ("по хэшу, постоянная", "длинные первыми"))
        for offset, value, color in ((-0.27, was["busiest"], INK), (0, was["chain"], WAS), (0.27, now["chain"], BETTER)):
            right.barh(y + offset, value, height=0.24, color=color)
        right.annotate(f"{ru(was['chain'] / was['busiest'], 1)} границы", (was["chain"], y), xytext=(5, 0), textcoords="offset points", va="center", fontsize=7.5, color=MUTED)
        right.annotate(f"{ru(now['chain'] / now['busiest'], 1)}", (now["chain"], y + 0.27), xytext=(5, 0), textcoords="offset points", va="center", fontsize=7.5, color=INK)
    right.set_yticks(range(len(scenes))), right.set_yticklabels([f"{ru(b, 0)} тел, {l} слоя" if l == 4 else f"{ru(b, 0)} тел, {l} слоёв" for b, l in scenes], fontsize=8)
    right.invert_yaxis(), right.set_xlim(0, 300), right.set_xlabel("пар", fontsize=8), right.set_title("проход против нижней границы Шеннона", fontsize=9), frame(right)
    right.legend(handles=[Patch(color=INK, label="граница: пар у самого занятого тела"), Patch(color=WAS, label="проход: раскраска по хэшу"),
                          Patch(color=BETTER, label="проход: длинные цепочки первыми")], frameon=False, fontsize=7.5, loc="upper left",
                 bbox_to_anchor=(0, -0.16))
    headline(fig, "Решатель сложных тел упирается в длину прохода, а не в число тел")
    save(fig, "gpu-analysis-law")


def cut():
    """Опыт H137: предел длины цепочки меняет цвета на длину — время не уходит."""
    data = rows("gpu-analysis-2026-11-26.jsonl", "chain_cut")
    limits_, labels = [1, 2, 3, 4, 8, 16, 0], ["1", "2", "3", "4", "8", "16", "без\nпредела"]
    fig, axes = plt.subplots(1, 2, figsize=(10.4, 3.0), gridspec_kw={"wspace": 0.25})
    for ax, key, title, top in ((axes[0], "colors", "цветов раскраски (не больше 64)", 70), (axes[1], "solver_ms", "стадия решателя, мс на кадр", 35)):
        for bodies, color in ((2000, BETTER), (10000, WORSE)):
            values = [next(r[key] for r in data if r["bodies"] == bodies and r["limit"] == limit) for limit in limits_]
            ax.plot(range(len(limits_)), [min(v, top) for v in values], "o-", color=color, linewidth=2, markersize=5, label=f"{ru(bodies, 0)} сложных тел")
            ax.annotate(ru(values[-1], 1), (len(limits_) - 1, values[-1]), xytext=(6, 0), textcoords="offset points", va="center", fontsize=8, color=INK)
        ax.set_xticks(range(len(limits_))), ax.set_xticklabels(labels, fontsize=8), ax.set_ylim(0, top), ax.set_title(title, fontsize=9)
        ax.set_xlabel("предел длины цепочки, пар", fontsize=8), ax.grid(axis="y", color=GRID, linewidth=0.8)
        for side in ("top", "right"):
            ax.spines[side].set_visible(False)
    axes[1].annotate("130 мс при пределе 1\n(за краем)", (0, 35), xytext=(8, -16), textcoords="offset points", fontsize=7.5, color=MUTED)
    axes[0].legend(frameon=False, fontsize=8, loc="upper right")
    headline(fig, "Резать цепочки бесполезно: цвета × длина цепочки остаются на месте (H137, отклонено)")
    save(fig, "gpu-analysis-chain-cut")


def result():
    """Итог H138: кадр было и стало (пять кругов попеременно) и отношение к Box3D."""
    timing, box = rows("gpu-analysis-2026-11-26.jsonl", "timing"), rows("gpu-analysis-2026-11-26.jsonl", "box3d")
    name = lambda r: ("кубы " if r["scene"] == "rain" else "сложные тела ") + ru(r["bodies"], 0) + (", 8 слоёв" if r.get("layers") == 8 else "")
    fig, (left, right) = plt.subplots(1, 2, figsize=(10.4, 3.2), gridspec_kw={"wspace": 0.5, "width_ratios": [1.2, 1]})
    for y, r in enumerate(timing):
        was, now = min(r["was_ms"]), min(r["now_ms"])
        left.barh(y - 0.17, was, height=0.3, color=WAS), left.barh(y + 0.17, now, height=0.3, color=BETTER)
        left.annotate(f"{ru(was, 1)}", (was, y - 0.17), xytext=(5, 0), textcoords="offset points", va="center", fontsize=8, color=MUTED)
        change = "без изменений" if abs(r["ratio"] - 1) < r["half_width"] else f"−{ru(100 * (1 - r['ratio']), 0)} % ± {ru(100 * r['half_width'], 1)}"
        left.annotate(f"{ru(now, 1)} мс  ({change})", (now, y + 0.17), xytext=(5, 0), textcoords="offset points", va="center", fontsize=8, color=INK)
    left.set_yticks(range(len(timing))), left.set_yticklabels([name(r) for r in timing], fontsize=8.5), left.invert_yaxis(), left.set_xlim(0, 62)
    left.set_xlabel("мс на кадр, наименьшее из пяти кругов", fontsize=8), left.set_title("кадр: было и стало", fontsize=9), frame(left)
    left.legend(handles=[Patch(color=WAS, label="было"), Patch(color=BETTER, label="стало")], frameon=False, fontsize=8, loc="lower right")
    for y, r in enumerate(box):
        if r["ratio_before"]:
            right.plot([r["ratio_before"], r["ratio"]], [y, y], color=GRID, linewidth=3, zorder=1), right.scatter([r["ratio_before"]], [y], s=40, color=WAS, zorder=3)
        right.scatter([r["ratio"]], [y], s=46, color=BETTER, zorder=3)
        right.annotate(f"{ru(r['ratio'], 2)} ± {ru(r['half_width'], 2)}", (r["ratio"], y), xytext=(8, 0), textcoords="offset points", va="center", fontsize=8, color=INK)
    right.axvline(1, color=INK, linewidth=1), right.annotate("наравне", (1, -0.45), xytext=(4, 0), textcoords="offset points", fontsize=7.5, color=MUTED)
    right.set_yticks(range(len(box))), right.set_yticklabels([name(r) for r in box], fontsize=8.5), right.invert_yaxis(), right.set_xscale("log")
    right.set_xlim(0.2, 5), right.set_ylim(len(box) - 0.5, -0.6), right.set_xticks([0.25, 0.5, 1, 2, 4]), right.set_xticklabels(["¼", "½", "1", "2", "4"])
    right.set_xlabel("Box3D на 12 потоках / карта: правее 1 — карта быстрее", fontsize=8), right.set_title("против Box3D", fontsize=9), frame(right)
    headline(fig, "Раскраска «длинные цепочки первыми»: сложные тела быстрее на 18–34 %, кубы — бит в бит")
    save(fig, "gpu-analysis-result")


if __name__ == "__main__":
    frames(), limits(), law(), cut(), result()
