#!/usr/bin/env python3
"""Рисунок отчёта docs/reports/verification-methods-2026-12-03.md: уход момента импульса роя без тяжести у трёх движков.

Числа — docs/reports/data/verification-2026-12-03.jsonl (программы compare-gpu, compare-box3d, compare-ours с ключами FREE,
GRAVITY=0, TRACE=1; стенд). Запуск без ключей переписывает docs/reports/figures/verification-*.svg. Оформление — status_figures.py.
"""
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from status_figures import BETTER, GRID, INK, MUTED, SURFACE, WAS, WORSE, plt, ru, save

DATA = Path(__file__).resolve().parents[2] / "docs/reports/data/verification-2026-12-03.jsonl"
ENGINES = (("box3d", "Box3D", WAS), ("gpu", "наша карта", BETTER), ("ours", "наш шаг на процессоре", INK))
FLOOR = 2.4e-6  # уход у роя без столкновений: разрешение прибора (состояние во float, шесть знаков следа)


def angular():
    """Наибольший уход момента импульса за 300 кадров в долях начального — от числа кубов."""
    rows = [json.loads(line) for line in DATA.read_text(encoding="utf-8").splitlines() if '"kind": "swarm_invariants"' in line]
    rows = [r for r in rows if not r["apart"] and r["frames"] == 300]
    fig, ax = plt.subplots(figsize=(8.6, 4.0))
    for key, name, color in ENGINES:
        part = sorted((r for r in rows if r["engine"] == key), key=lambda r: r["cubes"])
        xs, ys = [r["cubes"] for r in part], [max(r["angular_rel"], FLOOR) for r in part]
        ax.plot(xs, ys, color=color, linewidth=2, marker="o", markersize=8, markeredgecolor="white", markeredgewidth=2)
        shown = "меньше разрешения прибора" if ys[-1] <= FLOOR else ru(100 * ys[-1], 2) + " %"
        ax.annotate(f"{name}: {shown}", (xs[-1], ys[-1]), xytext=(8, 0), textcoords="offset points", va="center", fontsize=8, color=INK)
    ax.hlines(FLOOR, 45, 10000, color=MUTED, linewidth=0.8, linestyle=(0, (4, 3)))
    ax.set_xscale("log"), ax.set_yscale("log"), ax.set_xticks([64, 1000, 10000]), ax.set_xticklabels(["64", "1 000", "10 000"]), ax.minorticks_off()
    ax.set_xlim(45, 600000), ax.set_ylim(1e-6, 0.3)
    ax.set_yticks([1e-6, 1e-5, 1e-4, 1e-3, 1e-2, 1e-1]), ax.set_yticklabels(["0,0001 %", "0,001 %", "0,01 %", "0,1 %", "1 %", "10 %"])
    ax.set_xlabel("кубов в рое (логарифмическая шкала)", fontsize=8), ax.set_ylabel("уход момента импульса", fontsize=8)
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    ax.grid(color=GRID, linewidth=0.6), ax.set_axisbelow(True)
    fig.text(0.02, -0.07, "Рой кубов без тяжести и неподвижных тел, 300 кадров, 8 подшагов, частота контакта 30 Гц. Подпись — число при 10 000 кубов.\n"
             "Пунктир — разрешение прибора: уход у роя, в котором кубы не сталкиваются.", fontsize=8, color=MUTED)
    fig.suptitle("Момент импульса замкнутой системы: кто его сохраняет", x=0.02, y=1.02, ha="left", fontweight="bold")
    save(fig, "verification-angular")


def rows(kind):
    return [json.loads(line) for line in DATA.read_text(encoding="utf-8").splitlines() if f'"kind": "{kind}"' in line]


def coloring():
    """Отказ раскраски на рое из 100 000 кубов: пар и раундов раскраски по кадрам и число пар у тела в кадре отказа."""
    trace, failure = rows("coloring_trace")[-1], rows("coloring_failure")[-1]
    frames = range(1, len(trace["rounds_by_frame"]) + 1)
    fig, (pairs, rounds, bodies) = plt.subplots(1, 3, figsize=(12.2, 3.5), gridspec_kw={"width_ratios": (1, 1, 1.05)})
    pairs.plot(frames, [g / 1000 for g in trace["groups_by_frame"]], color=INK, linewidth=2)
    pairs.set_title("Пар с касанием, тыс.", fontsize=9), pairs.set_ylim(0, 560)
    rounds.plot(frames, trace["rounds_by_frame"], color=WORSE, linewidth=2)
    rounds.axhline(255, color=MUTED, linewidth=0.8, linestyle=(0, (4, 3))), rounds.text(1, 262, "предел 255 раундов", fontsize=8, color=MUTED)
    rounds.scatter([failure["frame"]], [255], marker="X", s=80, color=WORSE, edgecolor=SURFACE, linewidth=1.2, zorder=3)
    rounds.annotate("отказ", (failure["frame"], 255), xytext=(0, -26), textcoords="offset points", ha="center", fontsize=8, color=INK)
    rounds.set_title("Раундов раскраски за кадр", fontsize=9), rounds.set_ylim(0, 300)
    for ax in (pairs, rounds):
        ax.set_xlabel("кадр", fontsize=8), ax.set_xlim(1, 26), ax.grid(axis="y", color=GRID, linewidth=0.6), ax.set_axisbelow(True)
        ax.axvspan(9, 11, color=GRID, alpha=0.6, linewidth=0)
    pairs.text(11.4, 60, "кубы\nсошлись", fontsize=8, color=MUTED)
    names = list(failure["bodies_by_pairs"])
    counts = [failure["bodies_by_pairs"][name] for name in names]
    bars = bodies.barh(range(len(names)), counts, color=[WAS] * 4 + [WORSE] * 3, height=0.62)
    for bar, count in zip(bars, counts):
        bodies.text(max(count, 60) * 1.25, bar.get_y() + bar.get_height() / 2, ru(count, 0), va="center", fontsize=8, color=INK)
    bodies.set_xscale("log"), bodies.set_xlim(60, 600000), bodies.set_xticks([]), bodies.minorticks_off()
    bodies.set_yticks(range(len(names))), bodies.set_yticklabels(["до 8", "9–16", "17–32", "33–64", "65–128", "129–256", "больше 256"], fontsize=8), bodies.invert_yaxis()
    bodies.set_title("Кубов по числу пар в кадре отказа", fontsize=9), bodies.tick_params(axis="y", length=0)
    for ax in (pairs, rounds, bodies):
        for side in ("top", "right") + (("left", "bottom") if ax is bodies else ()):
            ax.spines[side].set_visible(False)
    fig.text(0.02, -0.09, "Рой из 100 000 кубов без тяжести сходится к центру; 8 подшагов, частота контакта 30 Гц. Цветов у раскраски 64: оранжевые строки — кубы, которым их\n"
             f"не хватает. У самого занятого куба {failure['most_pairs_per_body']} пары; в переполнении {ru(failure['overflow_pairs'], 0)} пар из {ru(failure['pairs'], 0)}.", fontsize=8, color=MUTED)
    fig.suptitle("Почему шаг обрывался: кубы вошли друг в друга, и раскраске не хватило раундов", x=0.02, y=1.04, ha="left", fontweight="bold")
    fig.tight_layout()
    save(fig, "verification-coloring")


SCENES = (("stack10", "Стопка из 10 кубов"), ("cube100", "Куб в 100 раз тяжелее на лёгком кубе"), ("pyramid55", "Пирамида из 55 кубов"), ("column100", "Столбик из 100 кубов"))
FAMILIES = (("ours", "наш шаг на процессоре", INK, ("ours",)), ("box3d", "Box3D", WAS, ("box3d", "box3dstiff")), ("gpu", "наша карта", BETTER, ("gpu", "gpustiff")))
LEAST, BROKEN = 1e-4, 500  # мм: меньше — «ошибки нет» (разрешение печати); больше — постройка развалилась


def frontier():
    """Ошибка осадки против точного ответа от времени кадра: три движка, подшаги 2…32, четыре сцены."""
    data = rows("accuracy_cost")
    fig, axes = plt.subplots(2, 2, figsize=(11.6, 7.6), sharex=True, sharey=True)
    for ax, (scene, title) in zip(axes.flat, SCENES):
        ax.axhspan(BROKEN, 3e5, color=GRID, alpha=0.55, linewidth=0)
        ax.text(0.985, 0.955, "развалилось", transform=ax.transAxes, ha="right", va="top", fontsize=8, color=MUTED)
        for key, name, color, parts in FAMILIES:
            # одна линия на движок: частота контакта растёт с подшагами (2 и 4 подшага — 30 Гц, дальше 60, 120, 240)
            line = sorted((r for r in data if r["scene"] == scene and (r["family"] == parts[-1] or r["family"] == parts[0] and (len(parts) == 1 or r["substeps"] <= 4))), key=lambda r: r["substeps"])
            flat = sorted((r for r in data if r["scene"] == scene and len(parts) == 2 and r["family"] == parts[0] and r["substeps"] >= 4), key=lambda r: r["substeps"])
            ax.plot([r["ms_frame"] for r in flat], [max(r["sink_error_mm"], LEAST) for r in flat], color=color, linewidth=1, linestyle=(0, (2, 2)), marker="o", markersize=3.5)
            ax.plot([r["ms_frame"] for r in line], [max(r["sink_error_mm"], LEAST) for r in line], color=color, linewidth=2, marker="o", markersize=7, markeredgecolor=SURFACE, markeredgewidth=1.5)
            for r in (line[0], line[-1]):
                ax.annotate(str(r["substeps"]), (r["ms_frame"], max(r["sink_error_mm"], LEAST)), xytext=(0, 7), textcoords="offset points", ha="center", fontsize=7, color=MUTED)
        ax.set_xscale("log"), ax.set_yscale("log"), ax.set_ylim(LEAST / 2.5, 3e5), ax.set_title(title, fontsize=9)
        ax.set_yticks([1e-4, 1e-2, 1, 100, 1e4]), ax.set_yticklabels(["меньше 0,0001", "0,01", "1", "100", "10 000"])
        ax.set_xlim(0.006, 14), ax.set_xticks([0.01, 0.1, 1, 10]), ax.set_xticklabels(["0,01", "0,1", "1", "10"]), ax.minorticks_off()
        ax.grid(color=GRID, linewidth=0.6), ax.set_axisbelow(True)
        for side in ("top", "right"):
            ax.spines[side].set_visible(False)
    for ax in axes[1]:
        ax.set_xlabel("время кадра, мс (логарифмическая шкала)", fontsize=8)
    for ax in axes[:, 0]:
        ax.set_ylabel("ошибка осадки, мм", fontsize=8)
    for key, name, color, parts in FAMILIES:
        axes[0, 0].plot([], [], color=color, linewidth=2, marker="o", markersize=7, markeredgecolor=SURFACE, label=name)
    axes[0, 0].plot([], [], color=MUTED, linewidth=1, linestyle=(0, (2, 2)), marker="o", markersize=3.5, label="частота контакта 30 Гц при любых подшагах")
    fig.legend(*axes[0, 0].get_legend_handles_labels(), frameon=False, fontsize=8, loc="upper left", bbox_to_anchor=(0.02, 0.965), ncol=4)
    fig.text(0.02, -0.035, "Ошибка — разность осадки верхнего куба и точного ответа (зазоры сцены), медиана 16 вариантов; время кадра — медиана, один поток. Числа у концов линий — подшаги (2 и 32).\n"
             "Сплошная линия — частота контакта растёт с подшагами (30 Гц до четырёх, затем 60, 120, 240); у нашего процессорного шага островок до 512 точек решается жёстко.\n"
             "Лучше — ниже и левее.", fontsize=8, color=MUTED)
    fig.suptitle("Точность против цены: кто на границе", x=0.02, y=1.0, ha="left", fontweight="bold")
    fig.tight_layout(rect=(0, 0, 1, 0.94))
    save(fig, "verification-frontier")


MOVES = (("turn", "поворот\nна 90°"), ("renumber", "порядок\nтел"), ("shift10", "сдвиг\n10 м"), ("shift100", "сдвиг\n100 м"), ("shift1000", "сдвиг\n1 000 м"))
QUIET = 1e-10  # мм: меньше — разности нет (округление double)


def symmetry():
    """На сколько уход тел вбок меняется от симметрии сцены: три движка, пять симметрий, три стоящие сцены."""
    data = rows("symmetry")
    fig, axes = plt.subplots(1, 3, figsize=(11.6, 4.4), sharey=True)
    for ax, (scene, title) in zip(axes, SCENES[:3]):
        for at, (key, name, color, parts) in enumerate(FAMILIES):
            found = {r["move"]: r for r in data if r["scene"] == scene and r["engine"] == key}
            xs = [k + 0.2 * (at - 1) for k in range(len(MOVES))]
            middle, worst = ([max(found[move][field], QUIET) for move, label in MOVES] for field in ("drift_diff_mm", "drift_diff_worst_mm"))
            ax.vlines(xs, middle, worst, color=color, linewidth=1.2)
            ax.plot(xs, middle, "o", color=color, markersize=7, markeredgecolor=SURFACE, markeredgewidth=1.5, linestyle="none", label=name)
        ax.set_yscale("log"), ax.set_ylim(QUIET / 3, 30), ax.set_title(title, fontsize=9)
        ax.set_yticks([1e-10, 1e-8, 1e-6, 1e-4, 1e-2, 1]), ax.set_yticklabels(["меньше 10⁻¹⁰", "10⁻⁸", "10⁻⁶", "0,0001", "0,01", "1"]), ax.minorticks_off()
        ax.set_xticks(range(len(MOVES))), ax.set_xticklabels([label for move, label in MOVES], fontsize=7)
        ax.grid(axis="y", color=GRID, linewidth=0.6), ax.set_axisbelow(True), ax.tick_params(axis="x", length=0)
        for side in ("top", "right"):
            ax.spines[side].set_visible(False)
    axes[0].set_ylabel("разность ухода вбок, мм", fontsize=8)
    fig.legend(*axes[0].get_legend_handles_labels(), frameon=False, fontsize=8, loc="upper left", bbox_to_anchor=(0.02, 0.93), ncol=3)
    fig.text(0.02, -0.06, "Точка — медиана по 16 вариантам сцены разности «прогон после симметрии минус прогон без неё», черта — до худшего варианта.\n"
             "Уход вбок — наибольшее горизонтальное смещение тела за 5 с. Физика от симметрии не зависит: всё, что выше нуля, шаг добавил от себя.", fontsize=8, color=MUTED)
    fig.suptitle("Симметрии сцены: что шаг добавляет от себя", x=0.02, y=1.0, ha="left", fontweight="bold")
    fig.tight_layout(rect=(0, 0, 1, 0.9))
    save(fig, "verification-symmetry")


HISTORY = (("cpu", "Процессор: пирамида из 1 015 кубов, один поток", "log"), ("gpu", "Карта: дождь из 100 000 кубов", "linear"))


def history():
    """Время кадра по коммитам ветки и переломы — соседние коммиты, между которыми оно изменилось больше шума и больше 3 %."""
    measured, steps = rows("speed_history"), [r for r in rows("speed_step") if r["step"]]
    fig, axes = plt.subplots(1, 2, figsize=(11.6, 4.4))
    for ax, (key, title, scale) in zip(axes, HISTORY):
        by = {}
        for r in measured:
            if r["series"] == key:
                by.setdefault(r["index"], []).append(r["ms_frame"])
        order = sorted(by)
        middle = [sorted(by[i])[len(by[i]) // 2] for i in order]
        ax.vlines(order, [min(by[i]) for i in order], [max(by[i]) for i in order], color=MUTED, linewidth=1)
        ax.plot(order, middle, color=INK, linewidth=1.5, marker="o", markersize=3.5)
        for r in (r for r in steps if r["series"] == key):
            color = WORSE if r["change_pct"] > 0 else BETTER
            ax.plot(r["to_index"], middle[order.index(r["to_index"])], "o", color=color, markersize=8, markeredgecolor=SURFACE, markeredgewidth=1.5, zorder=3)
            ax.annotate(f"{r['change_pct']:+.0f} %".replace("-", "−"), (r["to_index"], middle[order.index(r["to_index"])]), xytext=(6, 6 if r["change_pct"] > 0 else -12),
                        textcoords="offset points", fontsize=7, color=INK)
        ax.set_yscale(scale), ax.set_title(title, fontsize=9), ax.set_xlabel("номер коммита в ветке", fontsize=8), ax.grid(color=GRID, linewidth=0.6), ax.set_axisbelow(True)
        for side in ("top", "right"):
            ax.spines[side].set_visible(False)
    axes[0].set_ylabel("время кадра, мс", fontsize=8), axes[0].set_yticks([50, 100, 200, 300]), axes[0].set_yticklabels(["50", "100", "200", "300"]), axes[0].minorticks_off()
    fig.text(0.02, -0.06, "Точка — медиана кругов замера (все коммиты подряд, вперемежку), черта — от наименьшего до наибольшего. Цветная точка — перелом: соседние коммиты,\n"
             "парное отношение по кругам, интервал Стьюдента с поправкой на число сравнений не накрывает ноль, изменение больше 3 %. Оранжевая — медленнее, синяя — быстрее.", fontsize=8, color=MUTED)
    fig.suptitle("История скорости: где кадр менялся", x=0.02, y=1.0, ha="left", fontweight="bold")
    fig.tight_layout(rect=(0, 0, 1, 0.94))
    save(fig, "verification-history")


FAMILY = (("связь: разрыв, уход, зацепление", lambda m: not any(w in m for w in ("против", "за 1 с", "через 1 с", "энергия", "момент импульса"))),
          ("движение против точного ответа", lambda m: any(w in m for w in ("против", "за 1 с", "через 1 с"))),
          ("сохранение: энергия, момент импульса", lambda m: "энергия" in m or "момент импульса" in m))
STEPS = (("точный", "точный шаг", INK), ("быстрый", "быстрый шаг", BETTER))
SLOW = (("шарнир", "точный", "угол", "шарнир, точный шаг: угол маятника"), ("шарнир", "быстрый", "разрыв", "шарнир, быстрый шаг: разрыв точки"),
        ("трос", "точный", "положение", "трос, точный шаг: положение"), ("трос", "быстрый", "положение", "трос, быстрый шаг: положение"))


def joints():
    """Сочленения: наихудшая мерка каждого вида в долях допуска при 60 кадрах в секунду и как отказы уходят с частотой кадра."""
    measured = rows("joint_check")
    kinds = list(dict.fromkeys(r["joint"] for r in measured))
    fig, axes = plt.subplots(1, 4, figsize=(13.2, 4.6), gridspec_kw={"width_ratios": [1, 1, 1, 1.15]})
    for ax, (title, belongs) in zip(axes, FAMILY):
        for step, name, color in STEPS:
            worst = {k: max((r["value"] / r["tolerance"] for r in measured if r["joint"] == k and r["step"] == step and r["hertz"] == 60 and belongs(r["metric"])), default=None) for k in kinds}
            shown = [(max(v, 1e-12), len(kinds) - 1 - i + (0.14 if step == "точный" else -0.14)) for i, (k, v) in enumerate(worst.items()) if v is not None]
            ax.plot([x for x, _ in shown], [y for _, y in shown], "o", color=color, markersize=7, markeredgecolor=SURFACE, markeredgewidth=1.2, label=name)
        ax.axvspan(1, 100, color=WORSE, alpha=0.12, linewidth=0), ax.axvline(1, color=WORSE, linewidth=1)
        ax.set_xscale("log"), ax.set_xlim(3e-13, 100), ax.set_xticks([1e-12, 1e-8, 1e-4, 1]), ax.set_xticklabels(["≤ 10⁻¹²", "10⁻⁸", "10⁻⁴", "допуск"], fontsize=7)
        ax.set_yticks(range(len(kinds))), ax.set_yticklabels(kinds[::-1] if ax is axes[0] else [], fontsize=8), ax.set_ylim(-0.6, len(kinds) - 0.4)
        ax.set_title(title, fontsize=8), ax.minorticks_off(), ax.grid(color=GRID, linewidth=0.6), ax.set_axisbelow(True), ax.tick_params(axis="y", length=0)
    axes[2].legend(fontsize=7, frameon=False, loc="lower left")
    for (joint, step, word, name), style in zip(SLOW, ("-", "-", "--", "--")):
        part = sorted((r for r in measured if r["joint"] == joint and r["step"] == step and word in r["metric"]), key=lambda r: r["hertz"])
        color = dict((key, c) for key, _, c in STEPS)[step]
        axes[3].plot([r["hertz"] for r in part], [r["value"] / r["tolerance"] for r in part], style, color=color, linewidth=1.8, marker="o", markersize=6, markeredgecolor=SURFACE)
        axes[3].annotate(name, (240, part[-1]["value"] / part[-1]["tolerance"]), xytext=(7, 0), textcoords="offset points", va="center", fontsize=7, color=INK)
    axes[3].axhline(1, color=WORSE, linewidth=1), axes[3].set_xscale("log"), axes[3].set_yscale("log"), axes[3].set_xlim(52, 900), axes[3].set_xticks([60, 120, 240])
    axes[3].set_xticklabels(["60", "120", "240"]), axes[3].minorticks_off(), axes[3].set_yticks([0.1, 1, 10]), axes[3].set_yticklabels(["0,1", "допуск", "10"], fontsize=7)
    axes[3].set_title("отказы уходят с частотой кадра", fontsize=8), axes[3].set_xlabel("кадров в секунду", fontsize=8), axes[3].grid(color=GRID, linewidth=0.6), axes[3].set_axisbelow(True)
    for ax in axes:
        for side in ("top", "right"):
            ax.spines[side].set_visible(False)
    fig.text(0.02, -0.07, "Точка — наихудшая мерка вида в долях допуска, 60 кадров в секунду; закрашено — допуск превышен. Допуски записаны до прогона: связь — 0,01 мм и 10⁻⁵ рад,\n"
             "движение — 1 % пройденного (угол маятника — 0,01 рад), сохранение — 1 %. Справа: ошибка шарнира падает вчетверо на удвоение частоты, ошибка троса — вдвое.", fontsize=8, color=MUTED)
    fig.suptitle("Сочленения: двенадцать сцен с точным ответом в двух шагах", x=0.02, y=1.0, ha="left", fontweight="bold")
    fig.tight_layout(rect=(0, 0, 1, 0.94))
    save(fig, "verification-joints")


if __name__ == "__main__":
    angular(), coloring(), frontier(), symmetry(), history(), joints()
