"""Пять отношений внутри кругов, отдельные прогоны качества и независимый оракул поз."""
import argparse
import hashlib
import json
import math
import re
from datetime import datetime
from pathlib import Path
from statistics import mean, stdev

SCENES = ("editor-scene", "editor-bounded", "heap-8", "heap-27", "heap-64", "heapb-27", "heapb-64",
          "stack-pyr140", "stack-pyr285", "stack-pyr385", "stack-towers200", "column100", "column400",
          "stack-pyr385-j", "stack-towers200-j", "column400-j")
PROGRAMS = ("ours", "box")
LIMITS = (1, 1.25, 1.5)
TIME = re.compile(r"медиана ([\d.]+), 95 % [\d.]+, 99 % ([\d.]+), наибольший ([\d.]+)")
BOX = "470C64FB368408F46D74145A231F431D382AA8F8026A8242B3EB7148712545C9"


def read_text(path):
    raw = path.read_bytes()
    if raw.startswith((b'\xff\xfe', b'\xfe\xff')):
        return raw.decode('utf-16')
    return raw.decode('utf-8-sig')


def stamp(value):
    clock, fraction = value.removesuffix('Z').split('.')
    if not value.endswith('Z') or not re.fullmatch(r'\d{1,7}', fraction):
        raise ValueError(f'UTC timestamp: {value}')
    instant = datetime.fromisoformat(clock)
    seconds = (instant.toordinal()*24 + instant.hour)*3600 + instant.minute*60 + instant.second
    return seconds*10_000_000 + int(fraction.ljust(7, '0'))


def check_samples(load):
    if stamp(load["second_utc"]) - stamp(load["first_utc"]) < 7_000_000:
        raise ValueError("sampling interval")
    for sample in ("first", "second"):
        if set(load[sample]) != {"12", "13"} or any(not 0 <= x <= 25 for x in load[sample].values()):
            raise ValueError("CPU loads")


def load_run(root, phase, name, program, circle, position, images, inputs, *, realized_hulls=False):
    stem = root / phase / f"{circle}-{name}-{program}"
    meta = json.loads(read_text(stem.with_suffix(".json")))
    frames = 1200 if phase == "long" else 600
    args = ["32", "240", "480"] if program == "box" else ["realtime", "32", "--box3d"]
    expected = dict(protocol=9, phase=phase, program=program, scene=name, frames=frames, mask=0x2000,
                    threads=1, exit=0, round=circle, position=position, arguments=args)
    if any(meta.get(k) != v for k, v in expected.items()):
        raise ValueError(f"metadata: {stem}")
    for key, registry, digest in [(program, images, meta["exe_sha"]), (name, inputs, meta["scene_sha"])]:
        if not re.fullmatch(r"[A-F0-9]{64}", digest) or registry.setdefault(key, digest) != digest:
            raise ValueError(f"image or scene changed: {stem}")
    check_samples(meta["loads"])
    if not stamp(meta["loads"]["second_utc"]) <= stamp(meta["start_utc"]) < stamp(meta["end_utc"]):
        raise ValueError(f"load sample outside launch interval: {stem}")
    path = stem.with_suffix(".log")
    if hashlib.sha256(path.read_bytes()).hexdigest().upper() != read_text(stem.with_suffix(".ok")).strip():
        raise ValueError(f"checksum: {stem}")
    text = read_text(path)
    rows = TIME.findall(text)
    if len(rows) != 1:
        raise ValueError(f"timing: {stem}")
    metrics = tuple(map(float, rows[0]))
    trace = [json.loads(row) for row in text.splitlines() if row.startswith('{"frame":')]
    if [v["frame"] for v in trace] != list(range(frames)) or not 0 < metrics[0] <= metrics[1] <= metrics[2]:
        raise ValueError(f"incomplete run: {stem}")
    depth = None
    if phase == "overlap":
        match = re.search(r"frames=600 peak_mm=([\d.]+)", read_text(stem.with_suffix(".depth")))
        if not match:
            raise ValueError(f"pose oracle: {stem}")
        depth = float(match.group(1))
        oracle = json.loads(read_text(stem.with_suffix(".oracle.json")))
        check_samples(oracle["loads"])
        if images.setdefault("oracle", oracle["sha"]) != oracle["sha"]:
            raise ValueError("oracle image changed")
        pose_file = stem.with_suffix(".poses")
        if hashlib.sha256(pose_file.read_bytes()).hexdigest().upper() != oracle["poses_sha"]:
            raise ValueError(f"pose checksum: {stem}")
        if program == "ours":
            direct = re.search(r"перекрытие: наибольшее ([\d.]+) мм", text)
            if not direct or (not realized_hulls and abs(float(direct.group(1)) - depth) > 0.0051):
                raise ValueError(f"in-process and pose overlap differ: {stem}")
    return metrics, trace[-1], depth, meta, trace[599]


def rounds(root, phase, scenes, count, images, inputs, *, realized_hulls=False):
    result = {}
    previous = None
    for circle in range(1, count+1):
        for i in range(len(scenes)):
            n = (i+circle-1) % len(scenes)
            for pos in range(2):
                name, program = scenes[n], PROGRAMS[(pos+n+circle-1) % 2]
                run = load_run(root, phase, name, program, circle, pos, images, inputs, realized_hulls=realized_hulls)
                if previous and stamp(run[3]["start_utc"]) < previous:
                    raise ValueError(f"overlapping runs: {name}")
                previous = stamp(run[3]["end_utc"])
                result[name, program, circle] = run
    return result


def interval(data):
    center = mean(data)
    delta = 2.776 * stdev(data) / math.sqrt(5)
    return center, center-delta, center+delta


def cell(bounds):
    return "%.3f [%.3f; %.3f]" % bounds


def write_tables(root):
    images, inputs = {"box": BOX}, {}
    speeds = rounds(root, "time", SCENES, 5, images, inputs)
    long = rounds(root, "long", SCENES[7:], 1, images, inputs)
    overlaps = rounds(root, "overlap", SCENES[:7], 1, images, inputs)
    head = "| Сцена | Медиана | p99 | Максимум |"
    speed = [head, "|---|---:|---:|---:|"]
    absolute = [head, "|---|---:|---:|---:|"]
    failed = [0, 0, 0]
    medians = []
    repeated = []
    for scene in SCENES:
        for p in PROGRAMS:
            at_599 = speeds[scene, p, 1][1]
            others = [speeds[scene, p, r][1] for r in range(2, 6)]
            if scene in SCENES[7:]:
                others.append(long[scene, p, 1][4])
            if any(row != at_599 for row in others):
                repeated.append((scene, p))
        paired, raw = [], []
        for k, limit in enumerate(LIMITS):
            a, b = [[speeds[scene, p, r][0][k] for r in range(1, 6)] for p in PROGRAMS]
            bounds = interval([x/y for x, y in zip(a, b)])
            if k == 0:
                medians.append(bounds[0])
            failed[k] += bounds[2] > limit
            paired.append(cell(bounds))
            raw.append(f"{mean(a):.3f} / {mean(b):.3f}")
        speed.append("| " + " | ".join([scene, *paired]) + " |")
        absolute.append("| " + " | ".join([scene, *raw]) + " |")
    quality = ["| Сцена | Кадр | Перекрытие, мм | Уход, мм | Наклон, ° | Осадка, мм | Проходит |", "|---|---:|---:|---:|---:|---:|---|"]
    failures = []
    for scene in SCENES[:7]:
        a, b = [overlaps[scene, p, 1][2] for p in PROGRAMS]
        ok = a <= 1.1*b
        quality.append(f"| {scene} | 0–599 | {a:.4f} / {b:.4f} | — | — | — | {'да' if ok else 'нет'} |")
        if not ok:
            failures.append((scene, "overlap"))
    for scene in SCENES[7:]:
        for frame, runs in ((599, speeds), (1199, long)):
            a, b = [runs[scene, p, 1][1] for p in PROGRAMS]
            diffs = [a[k]-b[k] for k in ("away_mm", "tilt_deg")]
            ok = diffs[0] <= .5 and diffs[1] <= .02
            quality.append(f"| {scene} | {frame} | — | {a['away_mm']:.4f} / {b['away_mm']:.4f} | "
                           f"{a['tilt_deg']:.4f} / {b['tilt_deg']:.4f} | {a['drop_mm']:.4f} / {b['drop_mm']:.4f} | {'да' if ok else 'нет'} |")
            if not ok:
                failures.append((scene, frame))
    out = root / "tables"
    out.mkdir(exist_ok=True)
    for name, table in (("ratios", speed), ("times-ms", absolute), ("quality", quality)):
        (out / (name+".md")).write_bytes(("\n".join(table)+"\n").encode("utf-8"))
    result = dict(geomean=math.exp(mean(map(math.log, medians))), S1_failures=failed,
                  Q1_failures=failures, differing_trace_at_599=repeated, executables=images, scenes=inputs)
    (out / "gates.json").write_bytes((json.dumps(result, indent=2)+"\n").encode("utf-8"))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    write_tables(parser.parse_args().root)
