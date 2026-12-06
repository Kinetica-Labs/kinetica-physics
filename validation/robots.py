#!/usr/bin/env python3
"""Роботы против точного ответа: машинка, подъёмник, силы извне и ведомые тела — в Box3D, в нашем шаге и в массовом режиме.

Запускается на стенде из каталога сборки:
    python validation/robots.py [--box3d путь/compare-box3d] [--rows журнал.jsonl] [--traces следы.json]
    python validation/robots.py --field 10 100 1000 10000      # поле машинок: кадр и сколько машинок держит законы
    python validation/robots.py --scenes drone belt            # только названные сцены

Сцены — validation/engines/common.h (ROBOT=имя): у всех движков 8 подшагов, 60 кадров в секунду, трение 0,5,
контакт 60 Гц (с неподвижным телом 120 Гц); Box3D ещё и со своими настройками — 4 подшага, 30 Гц. Закон — число с точным ответом; допуск записан до первого прогона (2026-12-06)
и от движка не зависит. Код выхода 1 — наш движок нарушил закон, которого нет среди известных дыр (HOLES), или дыра закрылась
и из списка её пора убрать.

Машинка (4 с, замер со второй секунды: разгон закончен):
    скорость кузова        v sin(π/24) / (π/24) = 0,9971 м/с: 24-гранное колесо катится без скольжения      ± 2 %
    вращение колеса        −v / R = −6,667 рад/с относительно кузова: привод держит скорость (среднее)       ± 1 %
    увод вбок              0 мм на метр пути: сцена зеркальна                                                 ≤ 5
    высота кузова          0,25 м: колёса стоят на полу                                                        ± 5 мм
    наклон и поворот       0°                                                                                  ≤ 0,5°
    разрыв шарниров        0 мм                                                                                ≤ 1
Подъёмник (5 с; площадка с тремя кубами идёт вверх на 0,5 м/с и через 3 с встаёт на верхнем пределе 1,5 м):
    скорость подъёма       0,5 м/с (между 0,5 и 2,5 с)                                                         ± 1 %
    высота остановки       1,5 м над началом, в конце                                                          ± 5 мм
    перелёт предела        0 мм                                                                                ≤ 5
    подскок кубов          v² / (2 g) = 12,74 мм: площадка встала, кубы летят дальше                           ± 3 мм
    кубы в конце           на своих местах на площадке: уход 0 мм                                              ≤ 5
    разрыв ползуна, наклон 0 мм поперёк оси, 0°                                                                ≤ 1 мм, ≤ 0,2°
Поле (ROBOT=cars, CARS=N; 12 потоков у всех): у каждой машинки — законы одной: скорость, увод, высота и наклон в конце.
Силы извне, 2 с (сила и момент прикладываются перед каждым шагом):
    drone, hover           брусок 16 кг в воздухе под тягой 1,1 веса и моментом 0,1 Н·м (hover — тяга в свой вес, без момента):
                           скорость a t, высота a t² / 2, вращение τ t / I                                     ± 0,5 % и 0,1 мм
                           увод вбок 0 мм, наклон 0°                                                           ≤ 0,1 мм, ≤ 0,01°
    shove, hold            куб 8 кг на полу под силой 60 Н: a = F / m − μ g = 2,595 м/с² (hold — 30 Н, меньше трения
                           покоя 39,24 Н: стоит): скорость и путь                                              ± 2 % и 1 мм
                           увод вбок 0 мм, наклон 0°                                                           ≤ 5 мм, ≤ 0,5°
Ведомые тела, 3 с (тело без массы с заданной скоростью):
    belt                   площадка с кубами (RIDERS, по умолчанию 3) идёт вбок на 0,5 м/с: кубы отстают на v² / (2 μ g) = 25,48 мм   ± 3 мм
    hoist                  та же площадка идёт вверх на 0,2 м/с: кубы на местах, в конце                       ≤ 1 мм (в пути ≤ 5)
    pusher                 толкатель на 0,3 м/с через 5 см упирается в куб: сближение 50 мм                    ± 1 мм (в пути ± 2)
    у всех трёх            скорость ведомого тела ± 0,1 %; скорость кубов относительно него в конце            ≤ 0,005 м/с
"""
import argparse
import json
import math
import os
import statistics
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
EXE = ".exe" if os.name == "nt" else ""
OURS, MASS = (str(ROOT / f"build/validation/engines/{p}{EXE}") for p in ("compare-ours", "compare-gpu"))
ROLL = math.sin(math.pi / 24) / (math.pi / 24)
G = 9.81
LAG = 1000 * 0.5 ** 2 / (2 * 0.5 * G)  # мм: куб на площадке, пошедшей вбок на 0,5 м/с, при трении 0,5
# закон: (точный ответ, допуск) — в единицах закона
CAR = {"скорость кузова, м/с": (ROLL, 0.02 * ROLL), "вращение колеса, рад/с": (-1 / 0.15, 0.01 / 0.15), "увод вбок, мм на метр": (0, 5), "высота кузова, м": (0.25, 0.005), "наклон кузова, °": (0, 0.5),
       "поворот кузова, °": (0, 0.5), "разрыв шарниров, мм": (0, 1)}
LIFT = {"скорость подъёма, м/с": (0.5, 0.005), "высота остановки, м": (1.5, 0.005), "перелёт предела, мм": (0, 5), "подскок кубов, мм": (1000 * 0.25 / (2 * 9.81), 3),
        "кубы в конце: уход, мм": (0, 5), "разрыв ползуна, мм": (0, 1), "наклон площадки, °": (0, 0.2)}
# Известные дыры: (движок, сцена, закон) — почему. Лежат здесь, пока алгоритм их не закрыл.
LIMIT = {"наш быстрый шаг": 1000, "наш точный шаг": 0}  # поле крупнее — не берётся: кадр идёт секундами
QUEUE = "куски колеса принимаются в порядке записи, первый берёт всё трение (cubeSumGroups); 16 подшагов — в допуске"
EXACT = "причина не найдена; предел отрезков на кадр ни при чём (64, 256 и без предела — одно число)"
FEW = "одна-две машинки из ста выходят за 5 мм на метр на 8 подшагах; на 16 — все в допуске"
JITTER = "куб перед ведомым толкателем дрожит на 1–16 мм/с, зазор гуляет на 0,6 мм; причина не найдена (кандидат — остановка скольжения внутри отрезка, H112)"
HOLES = {("массовый режим, карта", "car_same", "увод вбок, мм на метр"): QUEUE, ("массовый режим, процессор", "car_same", "увод вбок, мм на метр"): QUEUE,
         **{("наш точный шаг", scene, law): EXACT for scene in ("car", "car_same") for law in ("увод вбок, мм на метр", "поворот кузова, °")},
         ("массовый режим, карта", "cars", "поле"): FEW, ("массовый режим, процессор", "cars", "поле"): FEW,
         ("наш точный шаг", "pusher", "ездоки в конце: скорость на ведомом, м/с"): JITTER}


def engines(box3d):
    """Движок: (программа, ключи, окружение, наш ли он)."""
    found = {"Box3D": (box3d, "8 60 60", {}, False), "Box3D, свои настройки": (box3d, "4", {}, False), "наш быстрый шаг": (OURS, "realtime 8", {}, True), "наш точный шаг": (OURS, "exact", {}, True),
             "массовый режим, карта": (MASS, "8 60 120", {}, True), "массовый режим, процессор": (MASS, "8 60 120", {"KP_DEVICE": "cpu"}, True)}
    return {name: e for name, e in found.items() if Path(e[0]).exists()}


def trace(engine, scene, frames, **environment):
    """След тела 0 по кадрам, позы всех роботов и время шага; None — программа не досчитала за 10 минут или упала."""
    exe, arguments, extra, _ = engine
    env = {**os.environ, "ROBOT": scene, "FRAMES": str(frames), **extra, **{k: str(v) for k, v in environment.items()}}
    try:
        out = subprocess.run([exe, *arguments.split()], capture_output=True, text=True, encoding="utf-8", errors="replace", env=env, timeout=600).stdout
    except subprocess.TimeoutExpired:
        return None
    rows = [json.loads(line) for line in out.splitlines() if line.startswith("{")]
    steps, last = [r for r in rows if "frame" in r], {r["kind"]: r for r in rows if "kind" in r}
    return {"frames": steps, "poses": last["robots"]["poses"], "ms_frame": last["robot"]["ms_frame"]} if len(steps) == frames and "robot" in last else None


def car_numbers(steps):
    """Замер со второй секунды: кадр 60 — начало, последний — конец."""
    first, last, later = steps[59]["at"], steps[-1]["at"], steps[59:]
    path, height = last[0] - first[0], [s["at"][1] for s in later]
    return {"скорость кузова, м/с": path / ((len(steps) - 60) / 60), "вращение колеса, рад/с": statistics.mean(s["drive"] for s in later), "увод вбок, мм на метр": 1000 * (last[2] - first[2]) / path if path else math.inf,
            "высота кузова, м": max(height, key=lambda y: abs(y - 0.25)), "наклон кузова, °": max(s["tilt_deg"] for s in later),
            "поворот кузова, °": max((s["yaw_deg"] for s in later), key=abs), "разрыв шарниров, мм": max(s["gap_mm"] for s in steps)}


def lift_numbers(steps):
    """Начало площадки — 0,1 м; подъём меряется между 0,5 и 2,5 с, остановка — в последнем кадре."""
    height = [s["at"][1] - 0.1 for s in steps]
    return {"скорость подъёма, м/с": (height[149] - height[29]) / 2, "высота остановки, м": height[-1], "перелёт предела, мм": 1000 * (max(height) - 1.5),
            "подскок кубов, мм": max(s["riders_mm"] for s in steps), "кубы в конце: уход, мм": steps[-1]["riders_mm"],
            "разрыв ползуна, мм": max(s["gap_mm"] for s in steps), "наклон площадки, °": max(s["tilt_deg"] for s in steps)}


def flight_laws(lift, spin):
    """Брусок в воздухе 2 с с ускорением вверх lift, м/с², и угловым spin, рад/с²."""
    return {"скорость подъёма, м/с": (2 * lift, 0.01 * lift + 1e-4), "набор высоты, м": (2 * lift, 0.01 * lift + 1e-4), "вращение, рад/с": (2 * spin, 0.01 * spin + 1e-4),
            "увод вбок, мм": (0, 0.1), "наклон, °": (0, 0.01)}


def flight_numbers(steps):
    """Последний кадр; начало — на высоте 1 м над началом координат."""
    last = steps[-1]
    return {"скорость подъёма, м/с": last["v"][1], "набор высоты, м": last["at"][1] - 1, "вращение, рад/с": last["spin"][1],
            "увод вбок, мм": 1000 * math.hypot(last["at"][0], last["at"][2]), "наклон, °": max(s["tilt_deg"] for s in steps)}


def shove_laws(force):
    """Куб 8 кг на полу 2 с под силой force, Н: a = force / m − μ g, а до μ m g — стоит."""
    a = max(0, force / 8 - 0.5 * G)
    return {"скорость куба, м/с": (2 * a, 0.04 * a + 1e-3), "путь куба, м": (2 * a, 0.04 * a + 1e-3), "увод вбок, мм": (0, 5), "наклон, °": (0, 0.5)}


def shove_numbers(steps):
    """Последний кадр; начало — x = −6 м."""
    last = steps[-1]
    return {"скорость куба, м/с": last["v"][0], "путь куба, м": last["at"][0] + 6, "увод вбок, мм": 1000 * abs(last["at"][2]), "наклон, °": max(s["tilt_deg"] for s in steps)}


def led_laws(speed, away, peak):
    """Ведомое тело идёт на speed, м/с; ездоки ушли от своих мест на нём на away в конце и не дальше peak в пути — (мм, допуск)."""
    return {"скорость ведомого тела, м/с": (speed, 0.001 * speed), "ездоки в конце: уход, мм": away, "ездоки: наибольший уход, мм": peak,
            "ездоки в конце: скорость на ведомом, м/с": (0, 0.005)}


def led_numbers(steps):
    """Скорость ведомого тела — по пути между первым и последним кадром."""
    return {"скорость ведомого тела, м/с": math.dist(steps[-1]["at"], steps[0]["at"]) / ((len(steps) - 1) / 60), "ездоки в конце: уход, мм": steps[-1]["riders_mm"],
            "ездоки: наибольший уход, мм": max(s["riders_mm"] for s in steps), "ездоки в конце: скорость на ведомом, м/с": steps[-1]["riders_m_s"]}


# сцена: (название, кадров, законы, чтение чисел из следа)
SCENES = {"car": ("машинка, колёса бортов записаны зеркально", 240, CAR, car_numbers), "car_same": ("машинка, колёса записаны одинаково", 240, CAR, car_numbers),
          "lift": ("подъёмник на ползуне с пределами", 300, LIFT, lift_numbers),
          "drone": ("брусок в воздухе: тяга 1,1 веса и момент 0,1 Н·м", 120, flight_laws(0.1 * G, 0.1 / (16 * 0.08 / 3)), flight_numbers),
          "hover": ("брусок в воздухе: тяга в свой вес", 120, flight_laws(0, 0), flight_numbers),
          "shove": ("куб на полу под силой 60 Н", 120, shove_laws(60), shove_numbers),
          "hold": ("куб на полу под силой 30 Н — меньше трения покоя", 120, shove_laws(30), shove_numbers),
          "belt": ("ведомая площадка с кубами идёт вбок на 0,5 м/с", 180, led_laws(0.5, (LAG, 3), (LAG, 3)), led_numbers),
          "hoist": ("ведомая площадка с кубами идёт вверх на 0,2 м/с", 180, led_laws(0.2, (0, 1), (0, 5)), led_numbers),
          "pusher": ("ведомый толкатель ведёт куб по полу на 0,3 м/с", 180, led_laws(0.3, (50, 1), (50, 2)), led_numbers)}


def table(scene, laws, numbers):
    """Таблица «закон → точный ответ → движки»: число и «да» или «НЕТ»."""
    names = list(numbers)
    print(f"\n### {SCENES[scene][0]}\n\n| Закон | Точный ответ | Допуск | " + " | ".join(names) + " |\n|---|---|---|" + "---|" * len(names))
    for law, (exact, tolerance) in laws.items():
        cells = []
        for name in names:
            value = numbers[name].get(law) if numbers[name] else None
            cells.append("не досчитал" if value is None else f"{value:.4f} {'да' if abs(value - exact) <= tolerance else '**НЕТ**'}")
        print(f"| {law} | {exact:.4g} | {tolerance:.3g} | " + " | ".join(cells) + " |")
    print("| кадр, мс | | | " + " | ".join(f"{numbers[n]['кадр, мс']:.3f}" if numbers[n] else "—" for n in names) + " |", flush=True)


def verdict(found, scene, laws, numbers):
    """Строки о нарушениях наших движков: новые — ошибка, известные дыры — справка, закрытые дыры — тоже ошибка (убрать из HOLES)."""
    failures = []
    for name, values in numbers.items():
        for law, (exact, tolerance) in laws.items():
            hole, holds = HOLES.get((name, scene, law)), values is not None and abs(values[law] - exact) <= tolerance
            if found[name][3] and not holds and not hole:
                failures.append(f"{name}, {scene}: «{law}» — {'не досчитал' if values is None else f'{values[law]:.4f}'} при {exact:.4g} ± {tolerance:.3g}")
            if hole and holds:
                failures.append(f"{name}, {scene}: дыра «{law}» закрыта ({values[law]:.4f}) — убрать из HOLES")
            if hole and not holds:
                print(f"  известная дыра: {name}, {scene}, «{law}» — {hole}")
    return failures


def columns(run):
    """След прогона столбцами — для рисунков отчёта: место тела 0 по осям, м, и уход ездоков, мм."""
    steps = run["frames"]
    return {**{axis: [round(s["at"][k], 5) for s in steps] for k, axis in enumerate("xyz")}, "riders_mm": [s["riders_mm"] for s in steps]}


def holds(pose):
    """Держит ли машинка поля законы одной машинки: место в кадре 60, место и наклон в кадре 240."""
    x0, _, z0, x, y, z, tilt = pose
    return abs((x - x0) / 3 - ROLL) <= CAR["скорость кузова, м/с"][1] and abs(1000 * (z - z0)) <= 5 * abs(x - x0) and abs(y - 0.25) <= 0.005 and tilt <= 0.5


def field(found, counts, rows):
    """Поле машинок: время кадра и сколько машинок держит законы; ответ — нарушения наших движков."""
    failures, known = [], []
    print("\n### Поле машинок: кадр, мс · держат законы · медиана скорости, м/с\n\n| Машинок | " + " | ".join(found) + " |\n|---|" + "---|" * len(found))
    for count in counts:
        cells = []
        for name, engine in found.items():
            run = trace(engine, "cars", 240, CARS=count, KP_THREADS=12) if count <= LIMIT.get(name, count) else None
            if run is None:
                cells.append("—" if count > LIMIT.get(name, count) else "не досчитал")
                continue
            good, speed = sum(holds(p) for p in run["poses"]), statistics.median((p[3] - p[0]) / 3 for p in run["poses"])
            cells.append(f"{run['ms_frame']:.2f} · {good} из {count} · {speed:.4f}")
            rows.append({"kind": "robot_field_law", "engine": name, "cars": count, "ms_frame": run["ms_frame"], "holding": good, "speed_median": speed})
            if engine[3] and good < count:
                (known if (name, "cars", "поле") in HOLES else failures).append(f"{name}, поле из {count} машинок: законы держат {good}")
        print(f"| {count} | " + " | ".join(cells) + " |", flush=True)
    print("".join(f"\n  известная дыра: {line} — {FEW}" for line in known))
    return failures


def laws(found, only, rows, traces):
    """Сцены с точным ответом (only — названные, иначе все): таблицы законов; ответ — нарушения наших движков."""
    failures = []
    for scene, (_, frames, rules, read) in SCENES.items():
        if only and scene not in only:
            continue
        numbers = {}
        for name, engine in found.items():
            run = trace(engine, scene, frames)
            traces[f"{name}|{scene}"] = run
            numbers[name] = None if run is None else {**read(run["frames"]), "кадр, мс": run["ms_frame"]}
            rows.append({"kind": "robot_law", "engine": name, "scene": scene, "numbers": numbers[name]})
        table(scene, rules, numbers)
        failures += verdict(found, scene, rules, numbers)
        card, host = traces.get(f"массовый режим, карта|{scene}"), traces.get(f"массовый режим, процессор|{scene}")
        if card and host and card["frames"] != host["frames"]:
            failures.append(f"{scene}: след массового режима на карте и на процессоре разный")
    return failures


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--box3d", default=str(ROOT / f"build-box3d-mt/compare-box3d-robots{EXE}"))
    parser.add_argument("--rows"), parser.add_argument("--traces"), parser.add_argument("--field", nargs="+", type=int), parser.add_argument("--scenes", nargs="+", choices=SCENES)
    arguments = parser.parse_args()
    found, traces, rows = engines(arguments.box3d), {}, []
    failures = field(found, arguments.field, rows) if arguments.field else laws(found, arguments.scenes, rows, traces)
    if arguments.rows:
        with open(arguments.rows, "a", encoding="utf-8") as out:
            out.writelines(json.dumps(row, ensure_ascii=False) + "\n" for row in rows)
    if arguments.traces and traces:
        Path(arguments.traces).write_text(json.dumps({key: run and columns(run) for key, run in traces.items()}, ensure_ascii=False), encoding="utf-8")
    print("\n" + ("\n".join("НЕТ  " + f for f in failures) if failures else "Наши движки держат все законы, кроме известных дыр."))
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
