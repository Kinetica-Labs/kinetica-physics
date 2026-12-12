"""Глубина на естественных траекториях. Обе программы передают позы одному прибору."""

import argparse
import json
import os
import re
import subprocess
from pathlib import Path

from box3d_atom_results import trace
from box3d_linux_run import ENGINES, SCENES, quiet, sha


def measure(scene, engine, data, out, oracle):
    key = f"{scene}-{engine}"
    base = data / f"baseline-1-{key}"
    identity = json.loads(base.with_suffix(".json").read_text())["identity"]
    exe = Path(identity["args"][3])
    scene_file = Path(identity["env"]["EDITOR_SCENE"])
    if sha(exe) != identity["exe_sha256"] or sha(scene_file) != identity["scene_sha256"]:
        raise ValueError(f"changed baseline image or scene: {key}")
    poses, log = out / f"{key}.poses", out / f"{key}.log"
    env = {k: v for k, v in os.environ.items() if not k.startswith(("KP_", "B3_"))}
    for name in ("SHIFT_M", "TURN", "SCENE", "REVERSE", "FRAME_TIMES_OUT"):
        env.pop(name, None)
    env.update(identity["env"], POSES_OUT=str(poses))
    env.pop("FRAME_TIMES_OUT")
    load = quiet()
    with log.open("wb") as stream:
        subprocess.run(identity["args"], env=env, stdout=stream, stderr=subprocess.STDOUT, check=True)
    signature = trace(log.read_text())
    if signature != trace(base.with_suffix(".log").read_text()):
        raise ValueError(f"natural trajectory changed: {key}")
    depth_load = quiet()
    cmd = ["taskset", "-c", "1", str(oracle), str(scene_file), str(poses), "600"]
    result = subprocess.check_output(cmd, text=True)
    (out / f"{key}.depth").write_text(result)
    match = re.fullmatch(r"frames=600 peak_mm=([0-9.]+)\npeak_frame=(\d+) a=(\d+) b=(\d+) part_a=(\d+) part_b=(\d+)\n", result)
    if not match:
        raise ValueError(f"invalid depth result: {key}")
    return dict(scene=scene, engine=engine, peak_mm=float(match[1]), frame=int(match[2]),
                pair=list(map(int, match.groups()[2:])), load=load, depth_load=depth_load,
                exe_sha256=sha(exe), scene_sha256=sha(scene_file), trace_sha256=signature,
                pose_sha256=sha(poses), oracle_sha256=sha(oracle), args=identity["args"], oracle_args=cmd)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("data", type=Path)
    parser.add_argument("oracle", type=Path)
    parser.add_argument("out", type=Path)
    args = parser.parse_args()
    out = args.out.resolve()
    out.mkdir(parents=True, exist_ok=True)
    records = []
    for index, scene in enumerate(SCENES):
        for engine in ENGINES[::1 if index == 0 else -1]:
            row = measure(scene, engine, args.data.resolve(), out, args.oracle.resolve())
            records.append(row)
            print(row["scene"], row["engine"], row["peak_mm"], row["frame"], row["pair"], flush=True)
    temp = out / "quality.json.tmp"
    temp.write_text(json.dumps(records, indent=2) + "\n")
    temp.replace(out / "quality.json")


if __name__ == "__main__":
    main()
