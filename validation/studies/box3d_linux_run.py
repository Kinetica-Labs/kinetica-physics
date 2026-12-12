"""Linux, CPU 1/13. Пять пар, естественные входы и повтор KPSTATE1 на двух кучах."""
import argparse
import hashlib
import json
import os
import subprocess
import time
from datetime import datetime, timezone
from pathlib import Path


SCENES = ("heap-64", "heapb-64")
ENGINES = ("ours", "box")
COMMANDS = {"ours": ["realtime", "32", "--box3d"], "box": ["32", "240", "480"]}


def sha(path):
    with path.open("rb") as stream:
        digest = hashlib.sha256()
        for block in iter(lambda: stream.read(1 << 20), b""):
            digest.update(block)
        return digest.hexdigest()


def snapshots():
    rows = {}
    for line in Path("/proc/stat").read_text().splitlines():
        key, *values = line.split()
        if key in ("cpu1", "cpu13"):
            ticks = list(map(int, values[:8]))
            rows[key] = sum(ticks), ticks[3] + ticks[4]
    if len(rows) != 2:
        raise ValueError("CPU 1 and 13 required")
    return rows


def quiet():
    start = snapshots()
    samples = []
    while len(samples) < 2:
        time.sleep(0.7)
        end = snapshots()
        load = {}
        for key, (total, idle) in end.items():
            elapsed = total - start[key][0]
            load[key] = 100.0 * (elapsed - idle + start[key][1]) / elapsed
        samples = samples + [load] if max(load.values()) <= 25 else []
        start = end
    return samples


def targets(mode, out, stem, scene, source, engine):
    env = {"FRAME_TIMES_OUT": out / (stem + ".frames")}
    if mode == "baseline":
        return env
    tape = out / (scene + "-" + source + ".kpstate")
    if mode == "plain":
        env.update(KP_ATOM_CLOCK=out / (stem + ".clock"), KP_ATOM_REPLAY=tape,
                   KP_ATOM_READBACK=out / (stem + ".readback"))
        return env
    env.update(KP_ATOM_CLOCK=out / (stem + ".clock"), KP_ATOM_BODIES=out / (stem + ".bodies"))
    if mode == "capture":
        env["KP_ATOM_CAPTURE"] = tape
    else:
        env.update(KP_ATOM_REPLAY=tape, KP_ATOM_READBACK=out / (stem + ".readback"))
    if mode == "keys":
        env["KP_ATOM_KEYS"] = out / (stem + ".keys")
    if mode.startswith("search-"):
        env["KP_ATOM_SEARCH"] = out / (stem + ".search.csv")
        env["KP_ATOM_SEARCH_CLOCK"] = "1" if mode == "search-clock" else "0"
    if mode == "routes":
        plan = (out / f"evidence-{scene}-{source}.keys.txt").read_text().splitlines()
        frames = {0, 17, 18, 19, 20, 22, 29, 30, 299, 599}
        frames.update(int(line.split()[0]) for line in plan)
        env.update(KP_ATOM_SEARCH=out / (stem + ".search.csv"), KP_ATOM_SEARCH_CLOCK="0",
                   KP_ATOM_ROUTE_KEYS=out / (stem + ".routes.csv"),
                   KP_ATOM_ROUTE_FRAMES=",".join(map(str, sorted(frames))))
    if mode == "packets":
        env["KP_SOLVER_PACKING"] = out / (stem + ".packets.csv")
    if mode == "sample":
        r = int(stem.split("-")[1])
        env.update(KP_SAMPLE_OUT=out / (stem + ".pc.csv"), KP_SAMPLE_PERIOD_US="1000",
                   KP_SAMPLE_PHASE_US=str((2*r-1)*100))
    if engine == "ours":
        env.update(KP_FRAME_STAGES=out / (stem + ".stages"), KP_ATOM_PACKING=out / (stem + ".packing"))
    else:
        env.update(B3_PROFILE="1", B3_TOUCH="1", B3_FRAMES_OUT=out / (stem + ".stages"))
    return env


def cases(mode):
    once = mode in ("capture", "keys", "routes", "packets")
    for r in range(1, 2 if once else 6):
        for s, scene in enumerate(SCENES):
            order = ENGINES if (r + s) % 2 else ENGINES[::-1]
            if mode in ("baseline", "capture"):
                for engine in order:
                    yield f"{mode}-{r}-{scene}-{engine}", scene, engine, engine
            else:
                for source in order:
                    engine_order = ENGINES if (r + s + ENGINES.index(source)) % 2 else ENGINES[::-1]
                    for engine in engine_order:
                        prefix = str(r) if mode == "replay" else (mode if once else f"{mode}-{r}")
                        yield f"{prefix}-{scene}-{source}-{engine}", scene, source, engine


def run(mode, folder, stem, scene, source, engine, exe, digest):
    scene_file = Path.home() / "CODE/kp-scenes" / (scene + ".txt")
    args = ["taskset", "-c", "1", str(exe), *COMMANDS[engine]]
    env = dict(TRACE="1", FRAMES="600", KP_THREADS="1", EDITOR_SCENE=str(scene_file))
    if engine == "box":
        env["B3_SPLIT"] = "1"
    extra = targets(mode, folder, stem, scene, source, engine)
    env.update({k: str(v) for k, v in extra.items()})
    identity = dict(exe_sha256=digest, scene_sha256=sha(scene_file), args=args, env=env)
    if "KP_ATOM_REPLAY" in extra:
        identity["input_sha256"] = sha(extra["KP_ATOM_REPLAY"])
    receipt = folder / (stem + ".json")
    if receipt.exists():
        record = json.loads(receipt.read_text())
        if record["identity"] != identity:
            raise ValueError(f"changed executable or input: {stem}")
        if all((folder / k).is_file() and (folder / k).stat().st_size == v for k, v in record["bytes"].items()):
            return
    clean = {k: v for k, v in os.environ.items() if not k.startswith(("KP_", "B3_"))}
    for k in ("SHIFT_M", "TURN", "POSES_OUT", "SCENE", "REVERSE"):
        clean.pop(k, None)
    log = folder / (stem + ".log")
    record = dict(identity=identity, load_pct=quiet(), start_utc=datetime.now(timezone.utc).isoformat())
    with log.open("wb") as stream:
        subprocess.run(args, env={**clean, **env}, stdout=stream, stderr=subprocess.STDOUT, check=True)
    frames = (folder / (stem + ".frames")).read_text().splitlines()
    if len(frames) != 600 or frames[-1].split(",")[0] != "599":
        raise ValueError(f"incomplete frames: {stem}")
    outputs = [p for name, p in extra.items() if isinstance(p, Path) and name != "KP_ATOM_REPLAY"]
    record["bytes"] = {p.name: p.stat().st_size for p in [*outputs, log]}
    if not all(record["bytes"].values()):
        raise ValueError(f"empty output: {stem}")
    tmp = receipt.with_suffix(".tmp")
    tmp.write_text(json.dumps(record, indent=2) + "\n")
    tmp.replace(receipt)
    print(stem, record["load_pct"], flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=("baseline", "capture", "plain", "replay", "keys", "search-clock", "search-count",
                                         "sample", "packets", "routes"))
    parser.add_argument("folder", type=Path)
    parser.add_argument("ours", type=Path)
    parser.add_argument("box", type=Path)
    args = parser.parse_args()
    folder = args.folder.resolve()
    folder.mkdir(parents=True, exist_ok=True)
    exes = {key: path.resolve() for key, path in zip(ENGINES, (args.ours, args.box))}
    hashes = {key: sha(path) for key, path in exes.items()}
    for stem, scene, source, engine in cases(args.mode):
        run(args.mode, folder, stem, scene, source, engine, exes[engine], hashes[engine])
    (folder / (args.mode + ".done")).write_text(json.dumps(hashes) + "\n")


if __name__ == "__main__":
    main()
