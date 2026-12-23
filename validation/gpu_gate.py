#!/usr/bin/env python3
"""Ворота карты: одна команда — один вердикт, не откатилась ли физика массового режима (gpu/).

Запускается на стенде из каталога сборки (нужны карта, numpy и build/gpu, build/validation/engines):
    python validation/gpu_gate.py            # сверка; код выхода 1 — что-то хуже
    python validation/gpu_gate.py --accept   # ответ изменён намеренно: переписать эталон хэшей
    python validation/gpu_gate.py --quick путь/gpu-cubes   # без карты (ctest mass-mode-hash): хэши пяти сцен на процессоре

Что проверяется:
1. gpu-probe: сдвиг тел, бруски, GJK и точки контакта на карте бит в бит как на процессоре.
2. Хэш состояния сцен против docs/reports/data/gpu-state-hash.txt и его совпадение при 1, 4 и 12 потоках (жёсткие острова до 64 пар —
   по умолчанию; четыре из пяти сцен проверки без карты — на пружинах, пятая — дождь с жёсткими островами); среди сцен —
   сочленения: цепи на шарнирах и машинки (моторные колёса, ползуны с пределами, приводы переключаются на ходу), и правки
   тел между шагами: внешние силы, импульсы, запись позы, ведомые тела.
3. Кучи: дождь 100 000 кубов и куча в 20 слоёв (16 подшагов, 240 и 120 Гц) — упавших нет.
4. Тела друг в друге (interpenetration.py) в куче сложных тел на трёх раскладках: пар брусков глубже 20 мм нет, глубже 5 мм —
   не больше трёх (H148, H149).
5. Посадка куба на стопку из пяти при 2, 4, 6 и 7,5 м/с: вход до контакта не больше 1 мм, стопка стоит (H150).
6. Жёсткое решение малых островов (KP_RIGID_PAIRS=32): хэш дождя в эталоне и не зависит от числа потоков; колонна из 31 куба
   стоит с осадкой не больше 0,1 мм; дождь из 1 000 кубов за 900 кадров успокаивается до 0,001 мм/с с осадкой не больше 0,01 мм
   (замерено 0,029 мм, 0,0002 мм/с и 0,0033 мм — docs/reports/gpu-rigid-repeat-2026-12-06.md).
7. Сон островов (KP_SLEEP=1): дождь из 20 000 кубов засыпает, девять взрывов будят его, куча засыпает снова; куча из 2 000
   сложных тел засыпает сама — не меньше чем в 4 раскладках (KP_SEED) из 8: кольцо, повисшее на перекладине ежа, качается без
   трения качения и держит свой остров: одна раскладка — лотерея (не засыпали 4 зерна из 16, mass-shapes-sleep-lottery в attempts.jsonl) — хэши в эталоне и не зависят от числа потоков; в конце спят не меньше 90 % тел (кубы,
   вылетевшие за стенки, ложатся на землю вокруг ящика и тоже засыпают). Куча сложных тел стережёт правило покоя: по скорости она не засыпала (спали 2 259 из 10 000).

Время кадра печатается, но в вердикт не входит: его сравнивают парами кругов с прежней сборкой (validation/CLAUDE.md).
"""
import json
import os
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "validation/studies"))
EXE = ".exe" if os.name == "nt" else ""
CUBES, COMPARE, PROBE = (str(ROOT / f"build/{p}{EXE}") for p in ("gpu/gpu-cubes", "validation/engines/compare-gpu", "gpu/gpu-probe"))
REFERENCE = ROOT / "docs/reports/data/gpu-state-hash.txt"
RIGID, CARS, FORCES = "дождь 20 000 кубов, жёсткие острова", "машинки и подъёмники, 300 тел", "силы и ведомые тела, 550 тел"
SLEEP, SLEEP_SHAPES = "куча после взрывов со сном, 20 000 кубов", "сложные тела со сном, 2 000"
QUICK = ("сложные тела 2 000", CARS, FORCES, SLEEP_SHAPES, RIGID)
# сцена: (KP_SCENE, ключи gpu-cubes, ключи окружения)
# Сцены QUICK, кроме RIGID, — на пружинах (KP_RIGID_PAIRS=0): так записан их эталон.
SPRINGS = {"KP_RIGID_PAIRS": 0}
SCENES = {"дождь 100 000 кубов": ("", "100000 300 8 10 60", {}), "сложные тела 2 000": ("shapes", "2000 300 8 4 60", SPRINGS), "сложные тела 10 000": ("shapes", "10000 300 8 4 60", {}),
          "куча в 20 слоёв": ("", "100000 300 16 20 240 120", {}), RIGID: ("", "20000 180 8 10 60", {"KP_RIGID_PAIRS": 32}),
          "цепи 2 000 звеньев": ("chains", "2000 300 8", {}), CARS: ("cars", "300 600 8", SPRINGS), FORCES: ("forces", "550 600 4", SPRINGS),
          SLEEP: ("", "20000 780 8 10 60", {"KP_SLEEP": 1, "KP_BLAST": 150, "KP_BLASTS": 9, "KP_BLAST_ROW": 3}),
          SLEEP_SHAPES: ("shapes", "2000 600 8 4 60", {"KP_SLEEP": 1, **SPRINGS})}
failures = []


def check(ok, text):
    print(("  да   " if ok else "  НЕТ  ") + text, flush=True)
    if not ok:
        failures.append(text)


def run(exe, arguments, **environment):
    env = {k: v for k, v in os.environ.items() if k not in ("KP_SCENE", "KP_SEED", "KP_THREADS", "KP_POSES", "KP_SERIES", "KP_SLEEP", "KP_BLAST", "KP_BLASTS", "KP_BLAST_ROW", "TRACE", "LANDING", "LANDING_STACK", "FRAMES", "RAIN", "RAIN_LAYERS", "RAIN_GAP_MM")}
    env.update({k: str(v) for k, v in environment.items() if v != ""})
    return subprocess.run([exe, *arguments.split()], capture_output=True, text=True, encoding="utf-8", errors="replace", env=env).stdout.splitlines()


def cubes(scene, **environment):
    """Итоговая строка gpu-cubes и хэш состояния."""
    kind, arguments, keys = SCENES[scene]
    lines = run(CUBES, arguments, KP_SCENE=kind, KP_HASH=1, **keys, **environment)
    return json.loads(next(l for l in reversed(lines) if l.startswith("{"))), next(l for l in lines if "хэш" in l).split(":")[1].split()[0]


def hashes(accept):
    reference = dict(l.rsplit(" ", 1) for l in REFERENCE.read_text(encoding="utf-8").splitlines()) if REFERENCE.exists() else {}
    found = {}
    for scene in SCENES:
        row, found[scene] = cubes(scene)
        print(f"         {scene}: кадр {row['frame_ms']:.2f} мс, упавших {row['fallen']}, перекрытие {row['overlap_mm']} мм")
        if not accept:
            check(reference.get(scene) == found[scene], f"хэш «{scene}»: {found[scene]}, эталон {reference.get(scene)}")
        if scene in ("дождь 100 000 кубов", "куча в 20 слоёв", RIGID):
            check(row["fallen"] == 0, f"«{scene}»: упавших {row['fallen']}")
        if scene == SLEEP:
            check(row["asleep"] >= 0.9 * row["cubes"], f"«{scene}»: в конце спят {row['asleep']} из {row['cubes']}")
        if scene == SLEEP_SHAPES:
            asleep = [row["asleep"]] + [cubes(scene, KP_SEED=seed)[0]["asleep"] for seed in range(1, 8)]
            calm = sum(a >= 0.9 * row["cubes"] for a in asleep)
            check(calm >= 4, f"«{scene}»: спят не меньше 90 % тел в {calm} раскладках из 8 (спят {', '.join(map(str, asleep))})")
    for scene in ("дождь 100 000 кубов", "сложные тела 2 000", RIGID, CARS, SLEEP, SLEEP_SHAPES):
        same = {cubes(scene, KP_THREADS=t)[1] for t in (1, 4, 12)} | {found[scene]}
        check(len(same) == 1, f"«{scene}»: ответ одинаков при 1, 4 и 12 потоках")
    if accept:
        REFERENCE.write_text("".join(f"{scene} {value}\n" for scene, value in found.items()), encoding="utf-8")
        print(f"         эталон переписан: {REFERENCE}")


def locked():
    import interpenetration
    poses = ROOT / "build/gate-poses.txt"
    for bodies in (9000, 10200, 11400):
        run(CUBES, f"{bodies} 300 8 4 60", KP_SCENE="shapes", KP_POSES=poses)
        mm = interpenetration.measure(str(poses))[0]
        check((mm > 20).sum() == 0 and (mm > 5).sum() <= 3, f"{bodies} сложных тел: пар брусков глубже 20 мм — {int((mm > 20).sum())}, глубже 5 мм — {int((mm > 5).sum())}, наибольшая {mm.max():.1f} мм")
    poses.unlink(missing_ok=True)


def landing():
    for speed in (2, 4, 6, 7.5):
        rows = [json.loads(l) for l in run(COMPARE, "16 240 120", TRACE=1, FRAMES=150, LANDING=speed, LANDING_STACK=5) if l.startswith("{")]
        hit = max(range(1, len(rows)), key=lambda f: rows[f - 1]["energy_J"] - rows[f]["energy_J"])  # кадр удара: наибольшая потеря энергии
        entry = max(r["overlap_mm"] for r in rows[:hit])
        check(entry <= 1 and rows[-1]["tilt_deg"] < 10, f"куб на стопку, {speed} м/с: вход до контакта {entry:.2f} мм, наклон в конце {rows[-1]['tilt_deg']:.2f}°")


def rigid():
    """Жёсткое решение малых островов: высокая колонна стоит без осадки, дождь успокаивается."""
    def sink(**environment):
        return json.loads(next(l for l in reversed(run(COMPARE, "8 60", KP_RIGID_PAIRS=32, **environment)) if l.startswith("{")))
    column = sink(RAIN=31, RAIN_LAYERS=31, RAIN_GAP_MM=1)
    check(column["standing"] == 31 and column["top_sink_median_mm"] <= 0.1, f"жёсткие острова, колонна из 31 куба: стоят {column['standing']}, осадка {column['top_sink_median_mm']} мм")
    rest = sink(RAIN=1000, FRAMES=900)
    check(rest["speed_median_mm_s"] <= 0.001 and rest["top_sink_median_mm"] <= 0.01,
          f"жёсткие острова, дождь 1 000 кубов за 900 кадров: скорость {rest['speed_median_mm_s']} мм/с, осадка {rest['top_sink_median_mm']} мм")


def quick(program):
    """Проверка ctest без карты: хэши сложных тел, сочленений, правок тел и сна на процессоре против эталона карты."""
    global CUBES
    CUBES, os.environ["KP_DEVICE"] = program, "cpu"
    reference = dict(l.rsplit(" ", 1) for l in REFERENCE.read_text(encoding="utf-8").splitlines())
    for scene in QUICK:
        found = cubes(scene)[1]
        check(found == reference[scene], f"хэш «{scene}» на процессоре: {found}, эталон карты {reference[scene]}")


def full():
    probe = run(PROBE, "")
    for name in ("Э1", "G1", "G2", "G3"):
        check(any(l.startswith(f"{name}: да") for l in probe), f"gpu-probe {name}: карта бит в бит как процессор")
    hashes("--accept" in sys.argv)
    locked()
    landing()
    rigid()


if __name__ == "__main__":
    quick(sys.argv[sys.argv.index("--quick") + 1]) if "--quick" in sys.argv else full()
    print("ХУЖЕ: " + "; ".join(failures) if failures else "НЕ ХУЖЕ")
    sys.exit(1 if failures else 0)
