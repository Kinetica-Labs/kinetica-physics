#!/usr/bin/env python3
"""Ведомая площадка с N кубами: время кадра и держит ли движок законы — предел числа тел на одном ведомом теле.

Запускается на стенде из каталога сборки:
    python validation/studies/led_platform.py 3 64 256 1024 [--rows журнал.jsonl]

Сцена — ROBOT=belt RIDERS=N (validation/engines/common.h): площадка идёт вбок на 0,5 м/с, кубы отстают на 25,48 мм и дальше едут
с ней. Законы и допуски — validation/robots.py (led_laws); у всех 8 подшагов и 12 потоков. Отставание — у куба, ушедшего дальше всех.
"""
import argparse
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import robots

SKIPPED = ("Box3D, свои настройки", "наш точный шаг")  # вторая настройка Box3D и шаг, у которого кадр идёт секундами


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("riders", nargs="+", type=int), parser.add_argument("--rows")
    arguments = parser.parse_args()
    found = {name: e for name, e in robots.engines(str(robots.ROOT / f"build-box3d-mt/compare-box3d-robots{robots.EXE}")).items() if name not in SKIPPED}
    laws, rows = robots.SCENES["belt"][2], []
    print("| Кубов | " + " | ".join(found) + " |\n|---|" + "---|" * len(found))
    for count in arguments.riders:
        cells = []
        for name, engine in found.items():
            run = robots.trace(engine, "belt", 180, RIDERS=count, KP_THREADS=12)
            if run is None:
                cells.append("не досчитал")
                continue
            numbers = robots.led_numbers(run["frames"])
            broken = [law for law, (exact, tolerance) in laws.items() if abs(numbers[law] - exact) > tolerance]
            cells.append(f"{run['ms_frame']:.2f} мс · {numbers['ездоки в конце: уход, мм']:.1f} мм · {'НЕТ' if broken else 'да'}")
            rows.append({"kind": "led_platform", "engine": name, "riders": count, "ms_frame": run["ms_frame"], "numbers": numbers, "broken": broken})
        print(f"| {count} | " + " | ".join(cells) + " |", flush=True)
    if arguments.rows:
        with open(arguments.rows, "a", encoding="utf-8") as out:
            out.writelines(json.dumps(row, ensure_ascii=False) + "\n" for row in rows)


if __name__ == "__main__":
    main()
