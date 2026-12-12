"""Разность естественных счётчиков через симметричный опыт 2×2 на двух входах KPSTATE1."""
import argparse
import csv
import json
from pathlib import Path

from box3d_linux_run import ENGINES, SCENES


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
    return compare(root, scene, natural, within, origins)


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
