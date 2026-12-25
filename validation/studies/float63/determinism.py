"""Проверка состояний всех тел в каждом кадре. Не использовать для времени."""
from pathlib import Path
import os
import subprocess

from rounds import RUNS, sha

OUT = Path("raw/states")
OBSERVER = r"""
// Тот же порядок, что в study-state-hash. Все байты, без округления при печати.
void observeState(const kp::World& world) {
    unsigned long long value = 1469598103934665603ull;
    for (const auto& body : world.bodies()) {
        const auto x = body.position, p = body.linearMomentum, l = body.angularMomentum;
        const auto q = body.orientation;
        for (auto v : {x.x, x.y, x.z, p.x, p.y, p.z, l.x, l.y, l.z, q.w, q.x, q.y, q.z}) {
            if (!kp::isFinite(v)) std::exit(3);
            unsigned char bytes[sizeof(v)];
            std::memcpy(bytes, &v, sizeof(v));
            for (unsigned char byte : bytes) value = (value ^ byte) * 1099511628211ull;
        }
    }
    std::fprintf(stderr, "%016llx\n", value);
}
"""


def build():
    source = Path("validation/engines/ours.cpp")
    copy = OUT / "states.cpp"
    code = source.read_text()
    step = "world.step(Real(dt));"
    assert code.count(step) == 1 and code.count("int main(") == 1
    copy.write_text(code.replace("int main(", OBSERVER + "int main(").replace(step, step + " observeState(world);"))
    subprocess.run(["g++", "-O3", "-DNDEBUG", "-std=c++17", "-ffp-contract=off", "-Iinclude",
                    "-I" + str(source.parent), "-c", copy, "-o", "bin/states.o"], check=True)
    for engine, lib in [("K", "bin/base.a"), ("N", "build/src/libkinetica-physics.a")]:
        subprocess.run(["g++", "bin/states.o", lib, "-lpthread", "-o", "bin/states-" + engine], check=True)


def run(scene, engine, threads):
    key = f"{scene}-{engine}{threads}"
    done = OUT / (key + ".hash")
    name, _, limit = scene.partition("@")
    path = Path.home() / "CODE/kp-scenes" / (name + ".txt")
    program = "bin/states-" + engine
    env = dict(EDITOR_SCENE=str(path), FRAMES="600", TRACE="1", KP_THREADS=str(threads), LC_ALL="C", PATH=os.defpath)
    cmd = [program, "realtime", "8"] + (["--direct-rows=" + limit] if limit else [])
    if done.exists():
        return
    tmp = done.with_suffix(".tmp")
    with tmp.open("wb") as hashes, (OUT / (key + ".log")).open("wb") as log:
        subprocess.run(cmd, env=env, stdout=log, stderr=hashes, check=True, timeout=1200)
    rows = tmp.read_text().splitlines()
    assert len(rows) == 600 and all(len(s) == 16 and int(s, 16) >= 0 for s in rows)
    tmp.replace(done)
    print(key, sha(program), sha(path), sha(done), flush=True)


if __name__ == "__main__":
    OUT.mkdir(exist_ok=True, parents=True)
    build()
    for case in RUNS[1:4] + RUNS[:1] + RUNS[4:]:
        for n in (1, 4, 12):
            run(case, "N", n)
        run(case, "K", 1)
    (OUT / "DONE").touch()
