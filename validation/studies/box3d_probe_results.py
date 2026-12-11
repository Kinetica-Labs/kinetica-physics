"""Проверить происхождение 48 диагностических запусков и сопоставить их с официальным следом."""
import argparse
import csv
import hashlib
import json
import math
import re
from pathlib import Path
from statistics import median
from box3d_results import SCENES, check_samples, read_text


def trace(path):
    return [json.loads(line) for line in read_text(path).splitlines() if line.startswith('{"frame":')]


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest().upper()


def read_probe(folder, official, scene, engine, images):
    name = f"{scene}-{engine}"
    csv_file, log = folder / (name + ".csv"), folder / (name + ".log")
    meta = json.loads(read_text(folder / (name + ".json")))
    program = "box" if engine == "box" else "ours"
    source = official / "time" / f"1-{scene}-{program}.json"
    original = json.loads(read_text(source))
    expected = {"arguments": original["arguments"], "scene_sha": original["scene_sha"],
                "affinity": 8192, "sha": images[program], "log_sha": digest(log), "csv_sha": digest(csv_file)}
    if any(meta.get(k) != v for k, v in expected.items()):
        raise ValueError(f"происхождение измерения {name}")
    check_samples(meta["loads"])
    observed, reference = trace(log), trace(source.with_suffix(".log"))
    if [r["frame"] for r in observed] != list(range(600)) or len(reference) != 600:
        raise ValueError(f"неполный след {name}")
    # Старый официальный прибор печатает меньше полей. Сравниваем общие физические величины.
    fields = ("frame", "away_mm", "drop_mm", "tilt_deg", "fastest_m_s")
    first = next((i for i, (a, b) in enumerate(zip(observed, reference))
                  if any(a[key] != b[key] for key in fields)), None)
    rows = list(csv.reader(read_text(csv_file).splitlines()))
    fp = [(int(r[1]), int(r[3]), float(r[5])) for r in rows if r[0] == 'fp']
    if [i for i, _, _ in fp] != list(range(600)) or any(not math.isfinite(t) or t <= 0 for _, _, t in fp):
        raise ValueError(f"неполная выборка MXCSR {name}")
    return rows, fp[300:], first, read_text(log)


def times(measurements):
    ordered = sorted(t for _, _, t in measurements)
    return f"{median(ordered):.4f} / {ordered[math.ceil(.99*len(ordered))-1]:.4f} / {ordered[-1]:.4f}"


def tabulate(folder, official):
    images = json.loads(read_text(folder / 'images.json'))
    table = ["| Сцена | Box3D, мс | K, мс | K с FTZ/DAZ, мс | Кадры с MXCSR.DE B / K / FTZ | Площадки / точки Box3D |",
             "|---|---:|---:|---:|---:|---:|"]
    result = {}
    impacts = []
    for scene in SCENES:
        runs = [read_probe(folder, official, scene, engine, images) for engine in ("box", "ours", "flush")]
        counts = [sum(bool(s & 2) for _, s, _ in r[1]) for r in runs]
        modes = [sorted({s & 0x8040 for _, s, _ in r[1]}) for r in runs]
        if modes[2] != [0x8040]:
            raise ValueError(f"FTZ/DAZ не установлен {scene}")
        touch = re.search(r'с точками (\d+), точек (\d+) ', runs[0][3])
        if not touch:
            raise ValueError(f"нет счётчика Box3D {scene}")
        cells = [times(r[1]) for r in runs]
        table.append("| " + " | ".join([scene, *cells, " / ".join(map(str, counts)), " / ".join(touch.groups())]) + " |")
        result[scene] = {"first_trace_difference": [r[2] for r in runs], "mxcsr_modes": modes,
                         "denormal_frames": counts, "median_ms": [median(t for _, _, t in r[1]) for r in runs]}
        if scene == "heap-8":
            for engine, (rows, _, _, _) in zip(("box", "ours"), runs):
                for row in rows:
                    if row[0] in ("mass_kg", "hull") or row[0] in ("frame", "point", "candidate", "support_m") and 17 <= int(row[1]) <= 20:
                        impacts.append([engine, *row])
    out = folder / "tables"
    out.mkdir(exist_ok=True)
    (out / "floating-point.md").write_bytes(("\n".join(table) + "\n").encode())
    (out / "probe.json").write_bytes((json.dumps(result, indent=2) + "\n").encode())
    with (out / "heap8-contact.csv").open("w", encoding="utf-8", newline="") as stream:
        csv.writer(stream, lineterminator="\n").writerows(impacts)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    parser.add_argument("official", type=Path)
    args = parser.parse_args()
    tabulate(args.folder, args.official)
