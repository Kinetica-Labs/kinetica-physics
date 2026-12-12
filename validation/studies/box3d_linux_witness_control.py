"""Проверка выбранных пар, внутреннего шара и замены вершин на естественном входе."""
import argparse
import json
import subprocess
from pathlib import Path

from box3d_linux_run import ENGINES, SCENES, quiet, run, sha


def probe(binary, arguments, destination):
    command = ["taskset", "-c", "1", str(binary), *map(str, arguments)]
    spec = dict(argv=command, exe_sha256=sha(binary), load_pct=quiet())
    with destination.with_suffix(".log").open("w") as log:
        subprocess.run(command, check=True, stdout=log, stderr=subprocess.STDOUT)
    spec["output_sha256"] = sha(destination)
    destination.with_suffix(".receipt").write_text(json.dumps(spec, indent=2) + "\n")


def observations(root, tool, plans):
    for name in SCENES:
        scene = Path.home() / "CODE/kp-scenes" / (name + ".txt")
        for engine in ENGINES:
            stem = "evidence-" + name + "-" + engine
            plan = root / (stem + ".keys.txt")
            rows = {tuple(map(int, line.split())) for line in plan.read_text().splitlines()}
            rows.update((18, 0, 2, 0, part) for part in (0, 1, 2))
            selected = plans / (stem + ".txt")
            selected.write_text("".join(" ".join(map(str, row)) + "\n" for row in sorted(rows)))
            target = plans / (stem + ".jsonl")
            tape = root / (name + "-" + engine + ".kpstate")
            probe(tool, ["keys", scene, tape, target, 600, selected], target)


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    for key in ("data", "witness", "matched", "counterexample", "output"):
        cli.add_argument(key, type=Path)
    args = cli.parse_args()
    out = args.output.resolve()
    out.mkdir(parents=True, exist_ok=True)
    folder = args.counterexample.resolve()
    target = out / "actual.json"
    scene = Path.home() / "CODE/kp-scenes/heap-64.txt"
    probe(args.witness.resolve(), ["certificate", scene, folder / "input.kpstate", target,
                                  1, folder / "probe.txt"], target)
    observations(args.data.resolve(), args.witness.resolve(), out)
    for name in SCENES:
        run("capture", out, f"capture-1-{name}-ours", name, "ours", "ours", args.matched.resolve(), sha(args.matched))
    (out / "controls.done").write_text("completed\n")
