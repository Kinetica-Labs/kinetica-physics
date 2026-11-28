#!/usr/bin/env python3
"""Ворота карты: одна команда — один вердикт, не откатилась ли физика массового режима (gpu/).

Запускается на стенде из каталога сборки (нужны карта, numpy и build/gpu, build/validation/engines):
    python validation/gpu_gate.py            # сверка; код выхода 1 — что-то хуже
    python validation/gpu_gate.py --accept   # ответ изменён намеренно: переписать эталон хэшей

Что проверяется:
1. gpu-probe: сдвиг тел, бруски, GJK и точки контакта на карте бит в бит как на процессоре.
2. Хэш состояния сцен против docs/reports/data/gpu-state-hash.txt и его совпадение при 1, 4 и 12 потоках.
3. Кучи: дождь 100 000 кубов и куча в 20 слоёв (16 подшагов, 240 и 120 Гц) — упавших нет.
4. Тела друг в друге (interpenetration.py) в куче сложных тел на трёх раскладках: пар брусков глубже 20 мм нет, глубже 5 мм —
   не больше трёх (H148, H149).
5. Посадка куба на стопку из пяти при 2, 4, 6 и 7,5 м/с: вход до контакта не больше 1 мм, стопка стоит (H150).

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
SCENES = {"дождь 100 000 кубов": ("", "100000 300 8 10 60"), "сложные тела 2 000": ("shapes", "2000 300 8 4 60"), "сложные тела 10 000": ("shapes", "10000 300 8 4 60"),
          "куча в 20 слоёв": ("", "100000 300 16 20 240 120")}
failures = []


def check(ok, text):
    print(("  да   " if ok else "  НЕТ  ") + text, flush=True)
    if not ok:
        failures.append(text)


def run(exe, arguments, **environment):
    env = {k: v for k, v in os.environ.items() if k not in ("KP_SCENE", "KP_THREADS", "KP_POSES", "KP_SERIES", "TRACE", "LANDING", "LANDING_STACK", "FRAMES", "RAIN")}
    env.update({k: str(v) for k, v in environment.items() if v != ""})
    return subprocess.run([exe, *arguments.split()], capture_output=True, text=True, encoding="utf-8", errors="replace", env=env).stdout.splitlines()


def cubes(scene, **environment):
    """Итоговая строка gpu-cubes и хэш состояния."""
    lines = run(CUBES, SCENES[scene][1], KP_SCENE=SCENES[scene][0], KP_HASH=1, **environment)
    return json.loads(next(l for l in reversed(lines) if l.startswith("{"))), next(l for l in lines if "хэш" in l).split(":")[1].split()[0]


def hashes(accept):
    reference = dict(l.rsplit(" ", 1) for l in REFERENCE.read_text(encoding="utf-8").splitlines()) if REFERENCE.exists() else {}
    found = {}
    for scene in SCENES:
        row, found[scene] = cubes(scene)
        print(f"         {scene}: кадр {row['frame_ms']:.2f} мс, упавших {row['fallen']}, перекрытие {row['overlap_mm']} мм")
        if not accept:
            check(reference.get(scene) == found[scene], f"хэш «{scene}»: {found[scene]}, эталон {reference.get(scene)}")
        if scene in ("дождь 100 000 кубов", "куча в 20 слоёв"):
            check(row["fallen"] == 0, f"«{scene}»: упавших {row['fallen']}")
    for scene in ("дождь 100 000 кубов", "сложные тела 2 000"):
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
    poses.unlink()


def landing():
    for speed in (2, 4, 6, 7.5):
        rows = [json.loads(l) for l in run(COMPARE, "16 240 120", TRACE=1, FRAMES=150, LANDING=speed, LANDING_STACK=5) if l.startswith("{")]
        hit = max(range(1, len(rows)), key=lambda f: rows[f - 1]["energy_J"] - rows[f]["energy_J"])  # кадр удара: наибольшая потеря энергии
        entry = max(r["overlap_mm"] for r in rows[:hit])
        check(entry <= 1 and rows[-1]["tilt_deg"] < 10, f"куб на стопку, {speed} м/с: вход до контакта {entry:.2f} мм, наклон в конце {rows[-1]['tilt_deg']:.2f}°")


if __name__ == "__main__":
    probe = run(PROBE, "")
    for name in ("Э1", "G1", "G2", "G3"):
        check(any(l.startswith(f"{name}: да") for l in probe), f"gpu-probe {name}: карта бит в бит как процессор")
    hashes("--accept" in sys.argv)
    locked()
    landing()
    print("ХУЖЕ: " + "; ".join(failures) if failures else "НЕ ХУЖЕ")
    sys.exit(1 if failures else 0)
