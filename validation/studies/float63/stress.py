"""Дополнительные проверки без хронометража. Запуск из корня снимка на стенде."""
import json
import os
from pathlib import Path
from random import Random
import subprocess

from rounds import RUNS, sha

SCENES = Path.home() / "CODE/kp-scenes"
COVERAGE = Path("raw/coverage")
JITTER = Path("raw/jitter")
SEEDS = (17, 37, 101, 509)


def instrument():
    # В отдельном файле печатаем число пар острова и число пар в полных пачках.
    source = Path("src/dynamics/time_stepping/SpringContacts.cpp")
    guard = "    if (packs * 16 < pairs.size()) return;"
    code = source.read_text()
    assert code.count(guard) == 1
    record = r'    std::fprintf(stderr, "%zu %zu\n", pairs.size(), 8 * packs);'
    output = COVERAGE / "coverage.cpp"
    output.write_text("#include <cstdio>\n" + code.replace(guard, record + "\n" + guard))
    subprocess.run(["g++", "-std=c++17", "-O3", "-DNDEBUG", "-ffp-contract=off", "-mavx2", "-Iinclude",
                    "-I" + str(source.parent), "-c", output, "-o", "bin/coverage.o"], check=True)
    obj = "build/validation/engines/CMakeFiles/compare-ours.dir/ours.cpp.o"
    subprocess.run(["g++", obj, "bin/coverage.o", "build/src/libkinetica-physics.a",
                    "-lpthread", "-o", "bin/coverage"], check=True)


def observe(path, engine, out, key, limit=""):
    env = dict(EDITOR_SCENE=str(path.absolute()), FRAMES="600", TRACE="1", KP_THREADS="1", LC_ALL="C", PATH=os.defpath)
    program = "bin/" + engine
    cmd = [program, "realtime", "8"] + (["--direct-rows=" + limit] if limit else [])
    with (out / (key + ".log")).open("wb") as log, (out / (key + ".rows")).open("wb") as rows:
        subprocess.run(cmd, env=env, stdout=log, stderr=rows, check=True, timeout=600)
    frames = [json.loads(t)["frame"] for t in (out / (key + ".log")).read_text().splitlines() if t.startswith('{"frame":')]
    assert frames == list(range(600))
    print(key, sha(program), sha(path), flush=True)


def perturb(seed):
    rng = Random(seed)
    lines = (SCENES / "stack-pyr285.txt").read_text().splitlines()
    for i, line in enumerate(lines):
        fields = line.split()
        if line.startswith("body ") and fields[1] != "0":
            for axis in (3, 5):
                fields[axis] = format(float(fields[axis]) + (2 * rng.random() - 1) * 1e-4, ".17g")
            lines[i] = " ".join(fields)
    path = JITTER / f"{seed}.txt"
    path.write_text("\n".join(lines) + "\n")
    return path


if __name__ == "__main__":
    for directory in (COVERAGE, JITTER):
        directory.mkdir(parents=True, exist_ok=True)
    instrument()
    for name in RUNS:
        scene, _, limit = name.partition("@")
        observe(SCENES / (scene + ".txt"), "coverage", COVERAGE, name, limit)
    for i, seed in enumerate(SEEDS):
        scene = perturb(seed)
        for engine in ("NK" if i % 2 else "KN"):
            observe(scene, engine, JITTER, f"{seed}-{engine}")
