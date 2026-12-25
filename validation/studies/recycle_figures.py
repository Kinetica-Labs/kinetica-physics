#!/usr/bin/env python3
"""Рисунки отчёта docs/reports/gpu-contact-recycling-2026-11-27.md: колонна кубов у карты и у Box3D с повторным использованием
площадки и без него, цена допуска (куб у края уступа), отбор четырёх точек площадки и итог на сценах сравнения.

Числа — строки docs/reports/data/gpu-recycle-2026-11-27.jsonl (программы compare-gpu и compare-box3d с ключами TRACE, RAIN,
LEDGE, VARIANT; прибор gpu-cubes; стенд). Запуск без ключей переписывает docs/reports/figures/gpu-recycle-*.svg; --png кладёт
рядом png. Оформление и цвета — status_figures.py.
"""
import json
import math
import statistics
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from status_figures import BETTER, GRID, INK, MUTED, SURFACE, WAS, WORSE, frame, plt, ru, save

DATA = Path(__file__).resolve().parents[2] / "docs/reports/data/gpu-recycle-2026-11-27.jsonl"
GRAVITY, HALF = 9.81, 0.05  # м/с²; полуребро куба дождя, м
FALLEN = 45  # наклон больше этого, ° — колонна упала


def rows(kind, **where):
    data = (json.loads(line) for line in DATA.read_text(encoding="utf-8").splitlines())
    return [r for r in data if r["kind"] == kind and all(r.get(k) == v for k, v in where.items())]


def headline(fig, text):
    fig.suptitle(text, x=0.02, y=1.06, ha="left", fontweight="bold")


def bare(ax):
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    ax.grid(color=GRID, linewidth=0.6), ax.set_axisbelow(True)


def greenhill(hertz):
    """Предел высоты колонны на мягких стыках под собственным весом: H³ = 1,959 ω² a / g (Greenhill, 1881)."""
    return (1.959 * (2 * math.pi * hertz) ** 2 * HALF / GRAVITY) ** (1 / 3)


def columns():
    """Наклон колонны через 10 с от высоты: Box3D с повторным использованием площадки и без, карта до правки и после."""
    series = (("Box3D", dict(engine="box3d", recycle_m=0.05), WAS, "-"), ("Box3D без повторного\nиспользования", dict(engine="box3d", recycle_m=0), WAS, (0, (3, 2))),
              ("карта", dict(engine="card", build="before"), WORSE, "-"), ("карта с площадкой из памяти:\nдопуск 5 мм", dict(engine="card", build="final_5mm"), BETTER, "-"))
    fig, axes = plt.subplots(1, 2, figsize=(10.4, 4.3), gridspec_kw={"wspace": 0.14}, sharey=True)
    top = 20  # полоса «упала» над шкалой наклона
    for ax, hertz in zip(axes, (30, 60)):
        for name, where, color, style in series:
            part = sorted(rows("column", hertz=hertz, **where), key=lambda r: r["height"])
            x, y = [r["height"] for r in part], [top if r["tilt_max_deg"] > FALLEN else r["tilt_end_deg"] for r in part]
            ax.plot(x, y, marker="o", color=color, linestyle=style, linewidth=2, markersize=5, markeredgecolor=SURFACE, markeredgewidth=1, label=name.replace("\n", " "))
        limit = greenhill(hertz)
        ax.axvline(limit, color=INK, linewidth=1, linestyle=(0, (1, 2)))
        ax.annotate(f"предел по формуле\n{ru(limit, 1)} куба", (limit, 0.045), xytext=(4, 0), textcoords="offset points", fontsize=7.5, color=MUTED)
        ax.axhspan(12, 32, color=WORSE, alpha=0.08, linewidth=0), ax.annotate("упала", (3.1, top), va="center", fontsize=8, color=WORSE)
        ax.set_xscale("log"), ax.set_yscale("log"), ax.set_ylim(0.04, 32), ax.set_xlim(2.8, 31)
        ticks = [3, 5, 7, 10, 14, 20, 28]
        ax.set_xticks(ticks), ax.set_xticklabels([str(t) for t in ticks]), ax.minorticks_off()
        ax.set_yticks([0.1, 0.3, 1, 3]), ax.set_yticklabels(["0,1°", "0,3°", "1°", "3°"])
        ax.set_title(f"частота контакта {hertz} Гц", fontsize=9), ax.set_xlabel("кубов в колонне", fontsize=8), bare(ax)
    axes[0].set_ylabel("наклон самого наклонённого куба\nчерез 10 с (логарифмическая шкала)", fontsize=8)
    axes[1].legend(frameon=False, fontsize=8, loc="center left", bbox_to_anchor=(1.0, 0.5))
    fig.text(0.02, -0.07, "Одна колонна кубов с ребром 10 см, сдвиг кубов до 5 мм, падают с 3 см; 8 подшагов, 600 кадров. Карта и Box3D без повторного использования\n"
             "площадки падают при одной и той же высоте — там, где колонне на мягких стыках положено терять устойчивость.", fontsize=8, color=MUTED)
    headline(fig, "Двойной запас высоты у Box3D даёт повторное использование площадки — оно же поднимает и карту")
    save(fig, "gpu-recycle-columns")


def clip(polygon, nx, nz, d):
    out = []
    for i, p in enumerate(polygon):
        q = polygon[(i + 1) % len(polygon)]
        dp, dq = nx * p[0] + nz * p[1] - d, nx * q[0] + nz * q[1] - d
        if dp <= 0:
            out.append(p)
        if dp * dq < 0:
            t = dp / (dp - dq)
            out.append((p[0] + t * (q[0] - p[0]), p[1] + t * (q[1] - p[1])))
    return out


def four_of(points, first):
    """Самая далёкая от первой и самые далёкие от их прямой по обе стороны — как patchOf (gpu/kernels/CubeKernels.cu)."""
    origin = points[first]
    far = max(range(len(points)), key=lambda k: (points[k][0] - origin[0]) ** 2 + (points[k][1] - origin[1]) ** 2)
    area = lambda k: (points[k][0] - origin[0]) * (points[far][1] - origin[1]) - (points[k][1] - origin[1]) * (points[far][0] - origin[0])
    return sorted({first, far, max(range(len(points)), key=area), min(range(len(points)), key=area)})


def reduction():
    """Площадка двух граней, повёрнутых вокруг нормали, — восьмиугольник; какие четыре точки из восьми брались и берутся."""
    a, turn = 1.0, math.radians(8)  # поворот преувеличен: в сцене 0,2°, вершины слились бы
    square = [(-a, -a), (a, -a), (a, a), (-a, a)]
    upper = [(math.cos(turn) * x - math.sin(turn) * z, math.sin(turn) * x + math.cos(turn) * z) for x, z in square]
    patch = upper
    for nx, nz in ((1, 0), (-1, 0), (0, 1), (0, -1)):
        patch = clip(patch, nx, nz, a)
    lopsided = min((four_of(patch, k) for k in range(len(patch))), key=lambda c: sum(patch[k][1] for k in c))
    skew = (0.8912, 0.4536)
    even = four_of(patch, max(range(len(patch)), key=lambda k: patch[k][0] * skew[0] + patch[k][1] * skew[1]))
    fig, axes = plt.subplots(1, 2, figsize=(8.2, 4.1), gridspec_kw={"wspace": 0.2})
    for ax, chosen, color, title in ((axes[0], lopsided, WORSE, "было: первая точка — любая из восьми"), (axes[1], even, BETTER, "стало: первая — крайняя вдоль косой оси")):
        for outline, style in ((square, "-"), (upper, (0, (3, 2)))):
            ax.plot(*zip(*(outline + outline[:1])), color=WAS, linewidth=1.2, linestyle=style)
        ax.fill(*zip(*[patch[k] for k in chosen]), color=color, alpha=0.18, linewidth=0)
        ax.plot(*zip(*patch), "o", color=WAS, markersize=5, markeredgecolor=SURFACE)
        ax.plot(*zip(*[patch[k] for k in chosen]), "o", color=color, markersize=9, markeredgecolor=SURFACE, markeredgewidth=1.5)
        centre = (statistics.mean(patch[k][0] for k in chosen), statistics.mean(patch[k][1] for k in chosen))
        ax.plot(0, 0, "+", color=INK, markersize=11, markeredgewidth=1.5), ax.plot(*centre, "x", color=color, markersize=9, markeredgewidth=2)
        ax.annotate("центр опоры", centre, xytext=(8, -12), textcoords="offset points", fontsize=8, color=color)
        ax.annotate("центр масс", (0, 0), xytext=(8, 6), textcoords="offset points", fontsize=8, color=INK)
        ax.set_aspect("equal"), ax.set_xlim(-1.35, 1.35), ax.set_ylim(-1.35, 1.35), ax.axis("off"), ax.set_title(title, fontsize=9)
    fig.text(0.02, -0.04, "Вид сверху: нижняя грань (сплошная) и верхняя, повёрнутая вокруг вертикали (штрих; поворот преувеличен). Общая площадка —\n"
             "восьмиугольник, решателю идут четыре точки. Глубины всех восьми равны, и «самую глубокую» выбирал шум округления: выходила\n"
             "опора из трёх углов и середины ребра, смещённая от центра масс — стопка стояла с наклоном.", fontsize=8, color=MUTED)
    headline(fig, "Четыре точки из восьми: опора была кособокой")
    save(fig, "gpu-recycle-reduction")


def standing(part):
    """Наибольшая высота колонны, что не упала (из измеренных)."""
    return max((r["height"] for r in part if r["tilt_max_deg"] <= FALLEN), default=0)


def resting(part):
    """Наибольший вылет центра стоящего куба за край уступа, мм: куб не упал и не опрокинулся; старт — в 200 мм от края."""
    return max(r["away_mm"] - 200 for r in part if r["drop_mm"] < 20 and r["tilt_deg"] < 20)


def tolerance():
    """Допуск повторного использования площадки: что он даёт (высота колонны) и чего стоит (куб висит за краем уступа)."""
    steps = [0.001, 0.005, 0.01, 0.02, 0.05]
    fig, axes = plt.subplots(1, 2, figsize=(10.4, 3.9), gridspec_kw={"wspace": 0.24})
    for hertz, color in ((30, WORSE), (60, BETTER)):
        tall = [standing(rows("column", engine="card", freeze=3, recycle_m=s, hertz=hertz)) for s in steps]
        axes[0].plot([1000 * s for s in steps], tall, marker="o", color=color, linewidth=2, markersize=6, markeredgecolor=SURFACE)
        axes[0].annotate(f"{hertz} Гц", (1000 * steps[0], tall[0]), xytext=(-6, -14 if hertz == 30 else 6), textcoords="offset points", fontsize=8, color=color)
        before = standing(rows("column", engine="card", build="before", hertz=hertz))
        axes[0].axhline(before, color=color, linewidth=1, linestyle=(0, (1, 2))), axes[0].annotate(f"без него: {before}", (55, before), xytext=(0, 3), textcoords="offset points", ha="right", fontsize=7.5, color=color)
    axes[0].set_ylim(0, 24), axes[0].set_ylabel("наибольшая стоящая колонна, кубов", fontsize=8), axes[0].set_title("что даёт: высота колонны", fontsize=9)
    hang = [resting(rows("ledge", engine="card", freeze=3, recycle_m=s, build="knockout")) for s in steps]
    axes[1].axhspan(0, 22, color=WORSE, alpha=0.08, linewidth=0), axes[1].annotate("центр куба за краем — куб обязан упасть", (1.05, 19), fontsize=7.5, color=WORSE)
    axes[1].plot([1000 * s for s in steps], hang, marker="o", color=BETTER, linewidth=2, markersize=6, markeredgecolor=SURFACE)
    axes[1].plot(50, resting(rows("ledge", engine="box3d", recycle_m=0.05)), "s", color=WAS, markersize=8, markeredgecolor=SURFACE)
    axes[1].annotate("Box3D", (50, resting(rows("ledge", engine="box3d", recycle_m=0.05))), xytext=(-8, -12), textcoords="offset points", ha="right", fontsize=8, color=MUTED)
    base = resting(rows("ledge", engine="card", build="before"))
    axes[1].axhline(base, color=INK, linewidth=1, linestyle=(0, (1, 2)))
    axes[1].annotate(f"без повторного использования: {ru(base, 1).replace('-', '−')} мм", (1.05, base), xytext=(0, -11), textcoords="offset points", fontsize=7.5, color=MUTED)
    axes[1].set_ylim(-20, 22), axes[1].set_ylabel("где ещё стоит куб: центр от края, мм", fontsize=8), axes[1].set_title("чего стоит: куб у края уступа", fontsize=9)
    for ax in axes:
        ax.set_xscale("log"), ax.set_xticks([1000 * s for s in steps]), ax.set_xticklabels([ru(1000 * s, 0) for s in steps]), ax.minorticks_off()
        ax.axvline(5, color=GRID, linewidth=6, zorder=0), ax.set_xlabel("допуск, мм (логарифмическая шкала)", fontsize=8), bare(ax)
    fig.text(0.02, -0.11, "Допуск — на сколько могут сдвинуться точки площадки, пока её не ищут заново. Слева — одна колонна кубов 10 см, 600 кадров. Справа — куб 10 см едет\n"
             "к краю уступа и тормозит трением; отмечен самый дальний вылет, при котором он остался стоять. Серая полоса — выбранный допуск 5 мм;\n"
             "у Box3D допуск 50 мм, и куб у него стоит с центром в 16 мм за краем.", fontsize=8, color=MUTED)
    headline(fig, "Чем больше допуск, тем выше стоит колонна — и тем дальше за край опоры висит тело")
    save(fig, "gpu-recycle-tolerance")


def stack():
    """Наклон стопки из 10 кубов через 5 с после посадки от размаха поворота слоёв вокруг вертикали."""
    series = (("карта", "card_before_search_1mm", WORSE, 0), ("карта: новый отбор точек\nи площадка из памяти", "card_h142_frozen_50mm", BETTER, 16), ("Box3D", "box3d", WAS, -12))
    fig, ax = plt.subplots(figsize=(7.2, 3.8))
    yaws = [0, 0.02, 0.2, 2]
    for name, config, color, lift in series:
        points = [(yaws.index(y), statistics.mean(r["tilt_deg"] for r in rows("stack", config=config, yaw_deg=y))) for y in yaws if rows("stack", config=config, yaw_deg=y)]
        ax.plot(*zip(*points), marker="o", color=color, linewidth=2, markersize=6, markeredgecolor=SURFACE)
        ax.annotate(name, points[-1], xytext=(8, lift), textcoords="offset points", va="center", fontsize=8, color=color)
    ax.set_yscale("log"), ax.set_ylim(0.001, 0.2), ax.set_yticks([0.002, 0.01, 0.05]), ax.set_yticklabels(["0,002°", "0,01°", "0,05°"]), ax.minorticks_off()
    ax.set_xticks(range(len(yaws))), ax.set_xticklabels(["0°", "0,02°", "0,2°", "2°"]), ax.set_xlim(-0.3, 4.6)
    ax.set_xlabel("размах поворота слоёв стопки вокруг вертикали", fontsize=8), ax.set_ylabel("наклон после посадки\n(логарифмическая шкала)", fontsize=8), bare(ax)
    fig.text(0.02, -0.07, "Сцена сравнения «стопка из 10 кубов», варианты 5 и 9 (среднее), 8 подшагов, 60 Гц. Без поворота слоёв площадка — четыре угла, и карта\n"
             "стоит как Box3D; с поворотом площадка — восьмиугольник, и прежний отбор четырёх точек давал кособокую опору.", fontsize=8, color=MUTED)
    headline(fig, "Стопка наклонялась только когда кубы повёрнуты друг к другу")
    save(fig, "gpu-recycle-stack")


def board():
    """Сцены сравнения: медиана 16 вариантов у Box3D, у карты до правки и после, по меркам, где что-то изменилось или мы отставали."""
    chosen = (("stack10", "drift_mm", "стопка из 10: уход вбок, мм"), ("stack10", "jitter_mm_s", "стопка из 10: дрожь, мм/с"), ("rubble36", "drift_mm", "осыпь: уход, мм"),
              ("cube100", "overlap_peak_mm", "куб 100:1: наибольшее перекрытие, мм"), ("cube100", "drift_mm", "куб 100:1: уход вбок, мм"), ("cube100", "jitter_mm_s", "куб 100:1: дрожь, мм/с"),
              ("gap1mm", "drift_mm", "два куба с зазором: уход, мм"), ("overlap", "drift_mm", "тело в теле: уход, мм"), ("pyramid55", "overlap_mm", "пирамида из 55: перекрытие, мм"),
              ("column100", "drift_mm", "столбик из 100: уход, мм"))
    fig, ax = plt.subplots(figsize=(8.8, 4.6))
    for y, (scene, metric, label) in enumerate(reversed(chosen)):
        value = {config: rows("board", config=config, scene=scene, metric=metric)[0]["median"] for config in ("box3d", "card_before", "card_final_5mm")}
        ax.plot([value["card_before"], value["card_final_5mm"]], [y, y], color=BETTER if value["card_final_5mm"] < value["card_before"] else WORSE, linewidth=2, solid_capstyle="round", zorder=1)
        ax.plot(value["box3d"], y, "s", color=WAS, markersize=8, markeredgecolor=SURFACE, zorder=2)
        ax.plot(value["card_before"], y, "o", color=SURFACE, markersize=7, markeredgecolor=INK, markeredgewidth=1.2, zorder=3)
        ax.plot(value["card_final_5mm"], y, "o", color=INK, markersize=7, markeredgecolor=SURFACE, zorder=4)
    ax.set_yticks(range(len(chosen))), ax.set_yticklabels([label for _, _, label in reversed(chosen)], fontsize=8)
    ax.set_xscale("log"), ax.set_xlim(0.05, 60000), ax.set_xlabel("меньше — лучше (логарифмическая шкала)", fontsize=8), bare(ax)
    for mark, text, x in (("s", "Box3D", 0.08), ("o", "карта до", 0.45), ("o", "карта после", 4.0)):
        ax.plot(x, len(chosen) + 0.1, mark, color=WAS if text == "Box3D" else SURFACE if text == "карта до" else INK, markeredgecolor=INK if text == "карта до" else SURFACE,
                markersize=7, clip_on=False)
        ax.annotate(text, (x, len(chosen) + 0.1), xytext=(8, 0), textcoords="offset points", va="center", fontsize=8, color=MUTED, annotation_clip=False)
    ax.set_ylim(-0.6, len(chosen) + 0.5)
    fig.text(0.02, -0.06, "Отрезок от «до» к «после» синий, где стало лучше, и оранжевый, где хуже; «после» — опытная сборка, допуск площадки 5 мм.\n"
             "8 подшагов, 60 Гц, медиана 16 вариантов. Столбик из 100 кубов падает в обеих сборках.", fontsize=8, color=MUTED)
    headline(fig, "Стопка стала ровнее, чем у Box3D; куб 100:1 на лёгком кубе сравнялся с ним")
    save(fig, "gpu-recycle-board")


def price():
    """Время кадра итоговой сборки к прежней: кучи, что перестали расползаться, и сцены, где всё стояло и раньше."""
    def interval(scene):
        old, new = (sorted(rows("speed2", scene=scene, build=b), key=lambda r: r["round"]) for b in ("before", "final_5mm"))
        ratios = [n["frame_ms"] / o["frame_ms"] for o, n in zip(old, new)]
        return statistics.mean(ratios), 2.776 * statistics.stdev(ratios) / math.sqrt(len(ratios))  # Стьюдент, 95 %, n = 5

    def heap(scene):
        return rows("heap", scene=scene, build="final_5mm")[0]["frame_ms"] / rows("heap", scene=scene, build="before")[0]["frame_ms"], 0

    items = (("куча 20 000 кубов, 10 слоёв, 30 Гц", heap("heap30x10")), ("куча 20 000, 14 слоёв, 60 Гц", heap("heap60x14")), ("куча 20 000, 20 слоёв, 60 Гц", heap("heap60x20")),
             ("куча 20 000, 20 слоёв, 30 Гц", heap("heap30x20")), ("дождь 100 000 кубов, 60 Гц", interval("rain100k")), ("2 000 сложных тел", interval("shapes2k")),
             ("10 000 сложных тел", interval("shapes10k")))
    fig, ax = plt.subplots(figsize=(8.4, 3.6))
    for y, (label, (ratio, half)) in enumerate(reversed(items)):
        color = BETTER if ratio < 1 else WORSE
        ax.plot([1, ratio], [y, y], color=color, linewidth=2, solid_capstyle="round"), ax.plot(ratio, y, "o", color=color, markersize=7, markeredgecolor=SURFACE, markeredgewidth=1.5)
        text = f"в {ru(1 / ratio, 1)} раза быстрее" if ratio < 0.8 else f"на {ru(100 * (1 - ratio), 0)} % быстрее" if ratio < 1 else f"на {ru(100 * (ratio - 1), 1)} ± {ru(100 * half, 1)} % дольше"
        ax.annotate(text, (ratio, y), xytext=(-8 if ratio < 1 else 8, 0), textcoords="offset points", va="center", ha="right" if ratio < 1 else "left", fontsize=8, color=MUTED)
    ax.axvline(1, color=INK, linewidth=1), ax.set_xscale("log"), ax.set_xlim(0.12, 1.9), ax.set_xticks([0.25, 0.5, 1]), ax.set_xticklabels(["0,25", "0,5", "1"]), ax.minorticks_off()
    ax.set_yticks(range(len(items))), ax.set_yticklabels([label for label, _ in reversed(items)], fontsize=8), ax.set_xlabel("время кадра: стало / было (логарифмическая шкала)", fontsize=8), bare(ax)
    fig.text(0.02, -0.09, "Кучи: один прогон 600 кадров (раньше они расползались — пар и работы было больше). Нижние три: 5 кругов попеременно, отношение внутри круга,\n"
             "интервал Стьюдента 95 %. Куча в 20 слоёв при 30 Гц расползается и теперь: предел колонны при допуске 5 мм — 14 кубов.", fontsize=8, color=MUTED)
    headline(fig, "Цена опытной сборки: где всё стояло и раньше, кадр на 5–10 % дольше")
    save(fig, "gpu-recycle-price")


def invariant():
    """Высота колонны против ухода момента импульса замкнутой системы: чем куплена устойчивость."""
    def drift(**where):
        return 100 * statistics.mean(r["angular_drift"] for r in rows("invariants", **where))

    points = [("", standing(rows("column", engine="card", build="before", hertz=30)), drift(engine="card", build="before"), WORSE, (8, 0)),
              ("", standing(rows("column", engine="box3d", recycle_m=0, hertz=30)), drift(engine="box3d", recycle_m=0.0), WAS, (8, 0)),
              ("Box3D", standing(rows("column", engine="box3d", recycle_m=0.05, hertz=30)), drift(engine="box3d", recycle_m=0.05), WAS, (-10, 0)),
              ("три точки: карта (оранжевая), Box3D без повторного использования (серая)\nи прежние плечи с общей точкой приложения силы (чёрная)",
               standing(rows("column", engine="card", build="common_point", recycle_m=0.05, hertz=30)), drift(engine="card", build="common_point"), INK, (10, -22))]
    points += [(name, standing(rows("column", engine="card", freeze=3, recycle_m=s, hertz=30)), drift(engine="card", build="final_5mm_code", recycle_m=s), BETTER, shift)
               for name, s, shift in (("площадка из памяти, 1 мм", 0.001, (10, 8)), ("5 мм", 0.005, (10, 0)), ("20 и 50 мм", 0.02, (-10, 0)), ("", 0.05, (0, 0)))]
    fig, ax = plt.subplots(figsize=(8.2, 4.4))
    for name, tall, lost, color, shift in points:
        ax.plot(tall, lost, "s" if color == WAS else "o", color=color, markersize=8, markeredgecolor=SURFACE, markeredgewidth=1.2)
        ax.annotate(name, (tall, lost), xytext=shift, textcoords="offset points", ha="left" if shift[0] > 0 else "right", va="center", fontsize=8, color=MUTED)
    ax.set_xlim(5, 22), ax.set_ylim(0, 11.5), ax.set_xticks([7, 10, 14, 20]), bare(ax)
    ax.set_xlabel("наибольшая стоящая колонна при 30 Гц, кубов", fontsize=8), ax.set_ylabel("уход момента импульса\nзамкнутой системы, %", fontsize=8)
    fig.text(0.02, -0.08, "По вертикали — рой из 27 и 125 кубов без тяжести и неподвижных тел (среднее): кубы сталкиваются и скользят, момент импульса обязан сохраняться.\n"
             "По горизонтали — одна колонна кубов 10 см, 600 кадров. Чёрная точка — те же прежние плечи, но сила приложена к обоим телам в одной точке.", fontsize=8, color=MUTED)
    headline(fig, "Высота колонны куплена моментом импульса: сохранили его — колонна снова падает")
    save(fig, "gpu-recycle-invariant")


def landing():
    """Цепной удар: колонна, все кубы которой падают разом (зазоры 3 см, 240 Гц), до правки запаса поиска и после неё."""
    fig, axes = plt.subplots(1, 2, figsize=(10.4, 4.1), gridspec_kw={"wspace": 0.24})
    series = [(name, sorted(rows("column_landing", build=build, hertz=240, gap_mm=30), key=lambda r: r["height"]), color)
              for name, build, color in (("запас — по скорости сближения в начале кадра", "dev_gpu_h145", WORSE), ("запас — и по движению тел навстречу", "h146", BETTER))]
    top = 20  # полоса «упала» над шкалой наклона
    for name, part, color in series:
        style = dict(marker="o", color=color, linewidth=2, markersize=5, markeredgecolor=SURFACE, markeredgewidth=1, label=name)
        axes[0].plot([r["height"] for r in part], [r["overlap_max_mm"] for r in part], **style)
        axes[1].plot([r["height"] for r in part], [top if r["tilt_max"] > FALLEN else r["tilt_end"] for r in part], **style)
    axes[0].axhline(100, color=INK, linewidth=1, linestyle=(0, (1, 2))), axes[0].annotate("ребро куба", (10, 100), xytext=(0, 4), textcoords="offset points", fontsize=7.5, color=MUTED)
    axes[0].set_yscale("log"), axes[0].set_ylim(0.1, 300), axes[0].set_yticks([0.1, 1, 10, 100]), axes[0].set_yticklabels(["0,1", "1", "10", "100"])
    axes[0].set_ylabel("наибольшее перекрытие кубов за прогон, мм\n(логарифмическая шкала)", fontsize=8), axes[0].set_title("на сколько куб входит в соседа", fontsize=9)
    axes[0].legend(frameon=False, fontsize=8, loc="center right")
    limit = greenhill(240)
    axes[1].axvline(limit, color=INK, linewidth=1, linestyle=(0, (1, 2)))
    axes[1].annotate(f"предел по формуле\n{ru(limit, 1)} куба", (limit, 0.3), xytext=(-4, 0), textcoords="offset points", ha="right", fontsize=7.5, color=MUTED)
    axes[1].axhspan(12, 32, color=WORSE, alpha=0.08, linewidth=0), axes[1].annotate("упала", (9.2, top), va="center", fontsize=8, color=WORSE)
    axes[1].set_yscale("log"), axes[1].set_ylim(0.01, 32), axes[1].set_yticks([0.01, 0.1, 1]), axes[1].set_yticklabels(["0,01°", "0,1°", "1°"])
    axes[1].set_ylabel("наклон самого наклонённого куба\nчерез 10 с", fontsize=8), axes[1].set_title("стоит ли колонна", fontsize=9)
    for ax in axes:
        ax.set_xticks([10, 14, 16, 20, 28]), ax.set_xlim(9, 30), ax.set_xlabel("кубов в колонне", fontsize=8), ax.minorticks_off(), bare(ax)
    fig.text(0.02, -0.09, "Колонна кубов с ребром 10 см: все кубы падают разом с зазорами 3 см; 32 подшага, 240 Гц, 600 кадров. Нижний куб встаёт внутри кадра, а следующий\n"
             "летит за ним с той же скоростью: скорость сближения в начале кадра равна нулю, и контакт между ними не искался.", fontsize=8, color=MUTED)
    headline(fig, "Цепной удар: куб влетал в соседа, вставшего внутри кадра")
    save(fig, "gpu-recycle-landing")


def stiffness():
    """Граница дрожи на плоскости «частота пар × частота с неподвижным телом» (в долях частоты подшагов) и кадр кучи в 20 слоёв."""
    def worst(r):
        return max(r["jitter_mm_s"].values())
    cells = [r for kind in ("stiffness_grid", "stiffness_scale") for r in rows(kind) if r["static_hertz"] <= 20 * r["substeps"]]  # пол не выше трети частоты подшагов
    sunk = {(r["hertz"], r["static_hertz"]) for r in rows("stiffness_grid_rain") if r["fallen"] > 1000}
    fig, axes = plt.subplots(1, 2, figsize=(10.4, 4.3), gridspec_kw={"wspace": 0.72, "width_ratios": (1.2, 1)})
    for label, color, marker, chosen in (("тела в покое: дрожь меньше 0,7 мм/с", BETTER, "o", lambda r, low: not low and worst(r) < 0.7), ("дрожь от 0,7 до 250 мм/с", WORSE, "o", lambda r, low: not low and worst(r) >= 0.7),
                                         ("пол слишком мягкий: куча оседает", WAS, "X", lambda r, low: low)):
        part = [r for r in cells if chosen(r, r["substeps"] == 8 and (r["hertz"], r["static_hertz"]) in sunk)]
        axes[0].scatter([r["hertz"] / (60 * r["substeps"]) for r in part], [r["static_hertz"] / (60 * r["substeps"]) for r in part], s=62, color=color, marker=marker, edgecolor=SURFACE, linewidth=1.2,
                        label=label, zorder=3)
    for r in rows("stiffness_grid", substeps=8):
        if "stands_max" in r and r["stands_max"]:
            axes[0].annotate(str(r["stands_max"]), (r["hertz"] / 480, r["static_hertz"] / 480), xytext=(0, -13), textcoords="offset points", ha="center", fontsize=7.5, color=INK)
    axes[0].plot([0.05, 0.5], [0.3, 0], color=INK, linewidth=1, linestyle=(0, (4, 2)), zorder=2, label="граница в коде: f + 1,5 f₀ = 1 / (2 h)")
    axes[0].annotate("Box3D", (0.125, 0.25), xytext=(7, 6), textcoords="offset points", fontsize=7.5, color=MUTED)
    axes[0].set_xlim(0.085, 0.41), axes[0].set_ylim(0.025, 0.40), axes[0].set_xticks([0.125, 0.1875, 0.25, 0.3125, 0.375]), axes[0].set_xticklabels(["1/8", "3/16", "1/4", "5/16", "3/8"])
    axes[0].set_yticks([0.0625, 0.125, 0.1875, 0.25]), axes[0].set_yticklabels(["1/16", "1/8", "3/16", "1/4"])
    axes[0].set_xlabel("частота контакта пар подвижных тел f, доля частоты подшагов", fontsize=8), axes[0].set_ylabel("частота контакта с неподвижным телом f₀,\nдоля частоты подшагов", fontsize=8)
    axes[0].set_title("где покоящиеся тела дрожат", fontsize=9), axes[0].legend(frameon=False, fontsize=7.5, loc="upper right"), bare(axes[0])
    bars = []
    for name, substeps, hertz, floor in (("16 подшагов:\nпары 120, пол 240 Гц", 16, 120, 240), ("32 подшага:\nпары 240, пол 480 Гц", 32, 240, 480),
                                         ("16 подшагов:\nпары 240, пол 120 Гц", 16, 240, 120), ("16 подшагов:\nпары 300, пол 120 Гц", 16, 300, 120)):
        part = rows("speed_t22", scene="rain100k_20", substeps=substeps, hertz=hertz, static_hertz=floor)
        bars.append((name, statistics.mean(r["frame_ms"] for r in part), part[0]["fallen"]))
    for k, (name, ms, fallen) in enumerate(bars):
        axes[1].barh(k, ms, height=0.5, color=WORSE if fallen else WAS if k == 1 else BETTER)
        axes[1].annotate(f"{ru(ms, 1)} мс — " + (f"упало {ru(fallen, 0)} кубов" if fallen else "стоит"), (ms, k), xytext=(5, 0), textcoords="offset points", va="center", fontsize=8, color=INK)
    axes[1].set_yticks(range(len(bars))), axes[1].set_yticklabels([b[0] for b in bars], fontsize=8), axes[1].invert_yaxis(), axes[1].set_xlim(0, 125)
    axes[1].set_xlabel("время кадра, мс (среднее пяти кругов)", fontsize=8), axes[1].set_title("куча в 20 слоёв, 100 000 кубов", fontsize=9), frame(axes[1])
    fig.text(0.02, -0.17, "Слева: каждая точка — прогон семи сцен сравнения (8–32 подшага, 60 кадров в секунду); дрожь — наибольшая из медиан по стопке, пирамиде, осыпи и кубу 100:1.\n"
             "Число у точки — самая высокая стоящая колонна кубов при 8 подшагах; настройка Box3D лежит на границе. Справа: у первых двух строк частота пола вдвое выше частоты пар,\n"
             "как у Box3D; у двух нижних пол мягче пар.", fontsize=8, color=MUTED)
    headline(fig, "Жёсткие пары и мягкий пол: высокая куча при вдвое меньшем числе подшагов")
    save(fig, "gpu-recycle-stiffness")


def locks():
    """Тела друг в друге: пары с точкой глубже 5 мм, которые находит полный поиск, по кадрам — и итог на десяти раскладках."""
    fig, axes = plt.subplots(1, 2, figsize=(10.4, 4.0), gridspec_kw={"wspace": 0.26})
    for name, build, color in (("прежняя сборка", "t22", WORSE), ("перенос площадки проверяет поворот", "h149", WAS), ("и запомненная ось меряет зазор тел", "h148+h149", BETTER)):
        part = sorted(rows("hidden_t23", build=build), key=lambda r: r["frame"])[1:]
        axes[0].plot([r["frame"] for r in part], [r["pairs_deep5"] for r in part], marker="o", color=color, linewidth=2, markersize=5, markeredgecolor=SURFACE, markeredgewidth=1, label=name)
        axes[0].annotate(str(part[-1]["pairs_deep5"]), (part[-1]["frame"], part[-1]["pairs_deep5"]), xytext=(7, 0), textcoords="offset points", va="center", fontsize=8, color=INK)
    axes[0].set_xlim(50, 275), axes[0].set_ylim(-6, 190), axes[0].set_xlabel("кадр", fontsize=8), axes[0].set_ylabel("пар кусков с точкой глубже 5 мм", fontsize=8)
    axes[0].set_title("сколько пар сидит друг в друге", fontsize=9), axes[0].legend(frameon=False, fontsize=8, loc="upper right"), bare(axes[0])
    layouts = sorted({r["bodies"] for r in rows("locks_h149") if r["bodies"] >= 9000})
    for name, build, color in (("прежняя сборка", "t22", WORSE), ("обе правки", "h149", BETTER)):
        deep = [next(r["pairs_deep20"] for r in rows("locks_h149", build=build, bodies=n)) for n in layouts]
        axes[1].scatter(range(len(layouts)), deep, s=52, color=color, edgecolor=SURFACE, linewidth=1.2, label=name, zorder=3)
    axes[1].set_xticks(range(len(layouts))), axes[1].set_xticklabels([ru(n / 1000, 1) for n in layouts], fontsize=8), axes[1].set_ylim(-3, 55)
    axes[1].set_xlabel("тел в куче, тысяч (десять раскладок)", fontsize=8), axes[1].set_ylabel("пар кусков с точкой глубже 20 мм\nв конце прогона", fontsize=8)
    axes[1].set_title("десять раскладок", fontsize=9), axes[1].legend(frameon=False, fontsize=8, loc="center right"), bare(axes[1])
    fig.text(0.02, -0.12, "Дождь сложных тел (табурет, ёж, уголок, тор), 8 подшагов, 60 Гц, 300 кадров. Пары считает полный поиск точек на позах кадра — без площадки из памяти и без оси прошлого\n"
             "кадра. Слева одна раскладка, 9 990 тел; на кадре 31, в разгар посадки, таких пар 799 у прежней сборки и 712 у новой.", fontsize=8, color=MUTED)
    headline(fig, "Тела друг в друге: контакт терялся при переносе площадки из памяти")
    save(fig, "gpu-recycle-locks")


def fast():
    """Быстрое тело: на сколько куб входит в стопку раньше, чем появляется контакт, и что правка сделала с временем кадра."""
    fig, axes = plt.subplots(1, 2, figsize=(10.4, 4.0), gridspec_kw={"wspace": 0.62, "width_ratios": (1.15, 1)})
    for name, part, color in (("брусок — половина пути во все стороны", rows("landing_u", tag="base", stack=5, substeps=16), WORSE),
                              ("брусок — весь свой путь вдоль осей", rows("landing_h150", stack=5, substeps=16), BETTER)):
        part = sorted(part, key=lambda r: r["speed"])
        axes[0].plot([r["speed"] for r in part], [r["overlap_before_mm"] for r in part], marker="o", color=color, linewidth=2, markersize=5, markeredgecolor=SURFACE, markeredgewidth=1, label=name)
    axes[0].set_xlabel("скорость куба перед стопкой, м/с", fontsize=8), axes[0].set_ylabel("вход в стопку до появления контакта, мм", fontsize=8), axes[0].set_ylim(-2, 40)
    axes[0].set_title("куб падает на стопку из пяти", fontsize=9), axes[0].legend(frameon=False, fontsize=8, loc="upper left"), bare(axes[0])
    scenes = (("дождь 100 000 кубов", "rain10"), ("дождь 300 000 кубов", "rain300k"), ("куча в 20 слоёв,\n16 подшагов", "heap20"), ("куча в 20 слоёв,\n8 подшагов", "rain20"),
              ("сложные тела 2 000", "shapes2k"), ("сложные тела 10 000", "shapes10k"))
    for k, (name, scene) in enumerate(scenes):
        old, fresh = (sorted(rows("speed_h150", scene=scene, build=b), key=lambda r: r["round"]) for b in ("h149", "h150"))
        change = [100 * (n["frame_ms"] / o["frame_ms"] - 1) for o, n in zip(old, fresh)]
        mean, half = statistics.mean(change), 2.776 * statistics.stdev(change) / math.sqrt(len(change))
        axes[1].barh(k, mean, height=0.5, color=BETTER if mean + half < 0 else WAS), axes[1].plot([mean - half, mean + half], [k, k], color=INK, linewidth=1.2)
        axes[1].annotate(f"{ru(mean, 1)} ± {ru(half, 1)} %", (mean - half, k), xytext=(-5, 0), textcoords="offset points", ha="right", va="center", fontsize=8, color=INK)
    axes[1].axvline(0, color=INK, linewidth=0.8), axes[1].set_yticks(range(len(scenes))), axes[1].set_yticklabels([n for n, _ in scenes], fontsize=8), axes[1].invert_yaxis()
    axes[1].set_xlim(-16, 1.5), axes[1].set_xlabel("время кадра к прежней сборке, %", fontsize=8), axes[1].set_title("цена: кадр стал короче", fontsize=9), frame(axes[1])
    fig.text(0.02, -0.12, "Слева: 16 подшагов, пары 240 Гц, пол 120 Гц, 60 кадров в секунду; куб с ребром 10 см за кадр на 6 м/с проходит 100 мм. Справа: пять кругов попеременно,\n"
             "отрезок — интервал Стьюдента 95 %; ячейка сетки теперь выбирается каждый кадр по наибольшему бруску поиска.", fontsize=8, color=MUTED)
    headline(fig, "Быстрое тело: брусок поиска по своему пути, сетка под кадр")
    save(fig, "gpu-recycle-fast")


if __name__ == "__main__":
    for figure in (columns, tolerance, stack, reduction, board, price, invariant, landing, stiffness, locks, fast):
        figure()
