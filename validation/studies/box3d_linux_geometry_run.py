"""Свежие запросы K и Box3D по одной геометрии KPSTATE1 на Linux."""
import argparse
import csv
import json
import os
import subprocess
from pathlib import Path

from box3d_linux_run import ENGINES, SCENES, quiet, sha


def one(exe, folder, scene, source, mode, r):
    tape = folder / (scene + "-" + source + ".kpstate")
    author = Path.home() / "CODE/kp-scenes" / (scene + ".txt")
    stem = folder / f"{mode}-{r}-{scene}-{source}"
    output = str(stem) if mode == "witness" else str(stem) + ".csv"
    args = ["taskset", "-c", "1", str(exe), mode, str(author), str(tape), output, "600"]
    first = "ours" if r % 2 else "box"
    spec = dict(argv=args, first=first, exe=sha(exe), tape=sha(tape), scene=sha(author))
    receipt = stem.with_suffix(".done")
    if receipt.exists():
        old = json.loads(receipt.read_text())
        if spec != old["identity"]:
            raise ValueError(f"inputs changed: {stem}")
        if all((folder / k).stat().st_size == n for k, n in old["bytes"].items()):
            return
    load = quiet()
    with stem.with_suffix(".log").open("wb") as stream:
        subprocess.run(args, check=True, env={**os.environ, "KP_ATOMS_FIRST": first},
                       stdout=stream, stderr=subprocess.STDOUT)
    with stem.with_suffix(".csv").open() as stream:
        frames = {int(row["frame"]) for row in csv.DictReader(stream)}
    if frames != set(range(600)):
        raise ValueError(f"incomplete frame set: {stem}")
    suffixes = (".csv", "-keys.csv", "-refused.csv", ".jsonl") if mode == "witness" else (".csv",)
    sizes = {stem.name + s: (folder / (stem.name + s)).stat().st_size for s in suffixes}
    partial = receipt.with_suffix(".partial")
    partial.write_text(json.dumps(dict(identity=spec, load_pct=load, bytes=sizes), indent=2) + "\n")
    partial.replace(receipt)
    print(stem.name, load, flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=("witness", "atoms"))
    parser.add_argument("folder", type=Path)
    parser.add_argument("exe", type=Path)
    opt = parser.parse_args()
    for repeat in range(1, 6 if opt.mode == "atoms" else 2):
        for index, name in enumerate(SCENES):
            for origin in (ENGINES if (repeat + index) % 2 else ENGINES[::-1]):
                one(opt.exe.resolve(), opt.folder.resolve(), name, origin, opt.mode, repeat)
    (opt.folder / (opt.mode + ".done")).write_text(sha(opt.exe) + "\n")
