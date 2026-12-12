"""Разность естественных счётчиков через симметричный опыт 2×2 на двух входах KPSTATE1."""
import argparse
import csv
import json
import math
import struct
from pathlib import Path

from box3d_linux_run import ENGINES, SCENES


def first_motion(folder, scene):
    paths = [folder / f"{scene}-{e}.kpstate" for e in ENGINES]
    result = {}
    with paths[0].open("rb") as left, paths[1].open("rb") as right:
        header = left.read(16)
        if right.read(16) != header or struct.unpack("<8sII", header) != (b"KPSTATE1", 65, 600):
            raise ValueError("unexpected state layout")
        for frame in range(600):
            if any(stream.read(4) != struct.pack("<I",frame) for stream in (left,right)):
                raise ValueError("bad frame number")
            for body in range(65):
                a,b = [struct.unpack("<13f", f.read(52)) for f in (left,right)]
                q,r = a[3:7],b[3:7]
                q = tuple(x/math.hypot(*q) for x in q)
                r = tuple(x/math.hypot(*r) for x in r)
                chord = min(math.dist(q,r), math.dist(q,tuple(-x for x in r)))
                mm = 1000*math.dist(a[:3],b[:3])
                deg = math.degrees(4*math.asin(min(1,chord/2)))
                for label, hit in (("position_1_mm", mm>=1), ("orientation_0.1_deg", deg>=0.1)):
                    if hit and label not in result:
                        result[label] = dict(pre_step_frame=frame, body=body, position_delta_mm=mm,
                                             angle_delta_deg=deg, k_position_m=a[:3], b_position_m=b[:3],
                                             speed_delta_m_s=math.dist(a[7:10],b[7:10]))
        if left.read(1) or right.read(1):
            raise ValueError("extra data after last frame")
    return result


def totals(stem, engine):
    path = stem.with_suffix(".packing" if engine == "ours" else ".stages")
    with path.open() as f:
        rows = list(csv.DictReader(f))
    if [int(row["frame"]) for row in rows] != list(range(600)):
        raise ValueError(f"incomplete frame sequence: {path}")
    names = ("patches" if engine == "ours" else "manifolds", "rows")
    return {metric: sum(int(r[k]) for r in rows) for metric, k in zip(("patches", "rows"), names)}


def measure(root, scene, origins):
    natural = {p: totals(root / f"capture-1-{scene}-{p}", p) for p in ENGINES}
    within = {}
    for source in ENGINES:
        for engine in ENGINES:
            runs = [totals(root / f"{r}-{scene}-{source}-{engine}", engine) for r in range(1, 6)]
            if any(x != runs[0] for x in runs[1:]):
                raise ValueError(f"operation counts changed across repeats: {scene} {source} {engine}")
            within[source, engine] = runs[0]
    result = compare(root, scene, natural, within, origins)
    result["first_motion"] = first_motion(root, scene)
    return result


def compare(root, scene, natural, within, origins):
    result = {}
    for metric in ("patches", "rows"):
        kk, kb, bk, bb = (within[s, e][metric] for s in ENGINES for e in ENGINES)
        actual = natural["ours"][metric] - natural["box"][metric]
        method = (kk - kb + bk - bb) / 2
        state = (kk - bk + kb - bb) / 2
        restore = natural["ours"][metric] - kk + bb - natural["box"][metric]
        if method + state + restore != actual:
            raise ValueError("the count decomposition did not close")
        data = dict(natural_k=natural["ours"][metric], natural_b=natural["box"][metric],
                    k_on_k=kk, b_on_k=kb, k_on_b=bk, b_on_b=bb, gap=actual,
                    common_state_engine=method, trajectory=state, own_replay=restore)
        if origins:
            features = []
            for source, k, b in zip(ENGINES, (kk, bk), (kb, bb)):
                obj = json.loads((root / f"evidence-{scene}-{source}.json").read_text())
                item = obj["signed_balance"][metric]
                if (item["live_K"], item["live_B"]) != (k, b):
                    raise ValueError(f"key counts do not match measured replays: {scene} {source} {metric}")
                features.append(item)
            parts = ["K_live_minus_cold", "K_hulls_minus_realized", "K_realized_minus_B_cold", "B_cold_minus_live"]
            split = {k: (features[0][k] + features[1][k])/2 for k in parts}
            if sum(split.values()) != method:
                raise ValueError("fresh-key decomposition did not close")
            data.update(split)
        result[metric] = {k: v / 600 for k, v in data.items()}
    return result


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("folder", type=Path)
    cli.add_argument("output", type=Path)
    cli.add_argument("--with-keys", action="store_true")
    args = cli.parse_args()
    result = {s: measure(args.folder, s, args.with_keys) for s in SCENES}
    args.output.write_text(json.dumps(result, indent=2) + "\n")
