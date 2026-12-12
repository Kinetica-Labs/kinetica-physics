"""Номера тяжёлых кадров естественного хода и отдельный диагностический замер тех же кадров."""
import argparse
import csv
import json
from pathlib import Path
from statistics import mean

from box3d_atom_results import ENGINES, FRAMES, ROUNDS, SCENES, group_times, stage_times


def frame_times(path):
    with path.open() as stream:
        rows = [(int(n), float(ms)) for n, ms in csv.reader(stream)]
    if [n for n, _ in rows] != list(range(FRAMES)) or min(ms for _, ms in rows) <= 0:
        raise ValueError(f"{path}: invalid sequence")
    return [ms for _, ms in rows]


def top(series):
    return sorted(range(FRAMES), key=lambda i: (-series[i], i))[:FRAMES//100]


def natural_tail(root, scene, engine):
    times = [frame_times(root/f"baseline-{r}-{scene}-{engine}.frames") for r in ROUNDS]
    floor = [min(column) for column in zip(*times)]
    peak = top(floor)
    selected_by_round = [top(v) for v in times]
    stages = (root/f"capture-1-{scene}-{engine}.stages").read_text()
    source = stage_times(stages, "flush" if engine == "ours" else "box")
    groups = [group_times(source[i], engine == "ours") for i in peak]
    return dict(slowest_frames_by_minimum=peak, minimum_ms=[floor[i] for i in peak],
                slowest_frames_by_round=selected_by_round,
                in_top_six_rounds=[sum(i in t for t in selected_by_round) for i in peak],
                separate_capture_stage_mean_ms={s: mean(row[s] for row in groups) for s in groups[0]},
                separate_capture_points_mean=mean(source[i]["rows"] for i in peak))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    results = {s:{e:natural_tail(args.runs,s,e) for e in ENGINES} for s in SCENES}
    args.output.write_text(json.dumps(results, indent=2, allow_nan=False) + "\n")
