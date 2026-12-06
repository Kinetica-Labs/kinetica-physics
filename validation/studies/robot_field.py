#!/usr/bin/env python3
"""Поле машинок массового режима: сколько роботов едет и стоит на колёсах, когда их тысячи (gpu-cubes, KP_SCENE=cars).

Запускается на стенде из каталога сборки:
    python validation/studies/robot_field.py [--device gpu|cpu] [--threads N] тел [тел ...]

Сцена — gpu/probe/CubeScenes.h, cars(): на каждые 15 тел дорожка с машинкой (кузов, четыре моторных колеса из пяти призм),
стенкой из девяти кубов и, у каждой четвёртой, площадкой на ползуне; приводы переключаются на ходу. По позам кузовов
(KP_POSES) на четырёх кадрах считается:
    скорость до стенки  путь кузова между кадрами 60 и 80, делённый на заданную скорость: едет — не меньше 0,90
    на колёсах          в кадре 600 (10 с: стенка пробита, два разворота): высота кузова 0,25 ± 0,03 м и наклон не больше 10°
    едет после 10 с     путь между кадрами 580 и 600 не меньше половины заданного
    повтор              хэш состояния двух прогонов по 600 кадров равен
Строка JSON на число тел; время кадра — среднее по прогону в 600 кадров.
"""
import argparse
import json
import math
import os
import statistics
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
CUBES = str(ROOT / f"build/gpu/gpu-cubes{'.exe' if os.name == 'nt' else ''}")


def run(count, frames, environment):
    """Позы тел по номеру (центр и поворот w x y z), итоговая строка прибора и хэш состояния."""
    with tempfile.TemporaryDirectory() as folder:
        poses = os.path.join(folder, "poses.txt")
        env = {**{k: v for k, v in os.environ.items() if not k.startswith("KP_")}, "KP_SCENE": "cars", "KP_POSES": poses, "KP_HASH": "1", **environment}
        out = subprocess.run([CUBES, str(count), str(frames), "8"], capture_output=True, text=True, encoding="utf-8", errors="replace", env=env).stdout.splitlines()
        rows = {}
        for line in open(poses, encoding="utf-8"):
            f = line.split()
            rows.setdefault(int(f[1]), [float(x) for x in f[4:11]])
    return rows, json.loads(next(l for l in reversed(out) if l.startswith("{"))), next(l for l in out if "хэш" in l).split(":")[1].split()[0]


def cars_of(count):
    """Машинки сцены: номер тела кузова, заданная скорость, м/с, и ряд поля (чем дальше ряд от середины, тем грубее float)."""
    lanes = max(1, count // 15)
    rows = max(1, int(math.sqrt(lanes / 24) + 0.5))
    across = (lanes + rows - 1) // rows
    return [(14 * lane + 4 * ((lane + 3) // 4), 1.5 + 0.25 * (lane % 5), abs(lane // across - rows // 2)) for lane in range(lanes)]


def tilt(q):
    """Наклон оси y тела от отвеса, °."""
    return math.degrees(math.acos(max(-1.0, min(1.0, 1 - 2 * (q[1] * q[1] + q[3] * q[3])))))


def field(count, environment):
    cars = cars_of(count)
    (at60, _, _), (at80, _, _), (at580, _, _), (at600, report, first) = (run(count, frames, environment) for frames in (60, 80, 580, 600))
    second = run(count, 600, environment)[2]
    start = [(at80[body][0] - at60[body][0]) / (speed / 3) for body, speed, _ in cars]
    late = [abs(at600[body][0] - at580[body][0]) / (speed / 3) for body, speed, _ in cars]
    standing = [abs(at600[body][1] - 0.25) <= 0.03 and tilt(at600[body][3:]) <= 10 for body, _, _ in cars]
    far = max(row for _, _, row in cars)
    edge = [ratio for ratio, (_, _, row) in zip(start, cars) if row == far]
    return {"kind": "robot_field", "bodies": report["cubes"], "cars": len(cars), "device": environment.get("KP_DEVICE", "gpu"), "threads": environment.get("KP_THREADS", ""),
            "frame_ms": report["frame_ms"], "start_speed_ratio": [min(start), statistics.median(start), max(start)], "driving_at_start": sum(r >= 0.9 for r in start),
            "edge_row_speed_ratio": [min(edge), statistics.median(edge), max(edge)], "on_wheels_at_10s": sum(standing),
            "driving_at_10s": sum(s and r >= 0.5 for s, r in zip(standing, late)), "broken": sum(not math.isfinite(sum(at600[body])) for body, _, _ in cars),
            "hash": first, "repeat": first == second}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--device", default="gpu"), parser.add_argument("--threads", default=""), parser.add_argument("counts", nargs="+", type=int)
    arguments = parser.parse_args()
    environment = {**({"KP_DEVICE": "cpu"} if arguments.device == "cpu" else {}), **({"KP_THREADS": arguments.threads} if arguments.threads else {})}
    for count in arguments.counts:
        print(json.dumps(field(count, environment), ensure_ascii=False), flush=True)


if __name__ == "__main__":
    sys.exit(main())
