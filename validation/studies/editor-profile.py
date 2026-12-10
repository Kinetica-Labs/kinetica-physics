"""VTune hotspots, подключение после старта пула. Windows, каталог kinetica-x."""
import os
import subprocess
import sys
import time
from pathlib import Path

VT = Path(os.environ["ProgramFiles(x86)"]) / "Intel/oneAPI/vtune/latest/bin64/vtune.exe"
root = Path.cwd()
out = root / "raw/round2/profile"
out.mkdir(parents=True, exist_ok=True)
flags = ["-O3", "-DNDEBUG", "-g", "-gcodeview", "-ffp-contract=off"]


def build(name, source, binary):
    common = [*flags, "-std=c++17", "-I", str(source / "include")]
    obj, app = out / f"{name}.obj", out / f"{name}.exe"
    original = binary / "validation/engines/CMakeFiles/compare-ours.dir/ours.cpp.obj"
    subprocess.run(["llvm-objcopy", "--redefine-sym", "main=editorProfileMain", original, obj], check=True)
    subprocess.run(["clang++", *common, root / "validation/studies/ProfileAttach.cpp", obj, binary / "src/libkinetica-physics.a", "-lpthread", f"-Wl,--pdb={app.with_suffix('.pdb')}", "-o", app], check=True)


def run(name, scene):
    stem = out / f"{name}-{scene}"
    env = dict(os.environ, KP_THREADS="1", FRAMES="600", EDITOR_SCENE=str(root.parent / f"kp-scenes/{scene}.txt"))
    options = ["32"] if name == "ordinary" else ["8", "--updates=1", "--recycle=0.05", "--spec=0.02"]
    with subprocess.Popen([out/f"{name}.exe", "realtime", *options], stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, env=env) as app:
        if app.stdout.readline().strip() != b"READY":
            raise RuntimeError("profile target failed before simulation")
        with stem.with_suffix(".collect").open("wb") as log:
            collector = subprocess.Popen([VT, "-collect", "hotspots", "-knob", "sampling-mode=sw", "-result-dir", stem, "-target-pid", str(app.pid)], stdout=log, stderr=log)
            try:
                for _ in range(120):
                    if b"Collection started" in stem.with_suffix(".collect").read_bytes() or collector.poll() is not None:
                        break
                    time.sleep(0.25)
                output, _ = app.communicate(input=b"\n", timeout=100)
                stem.with_suffix(".run").write_bytes(output)
                collector.wait(timeout=90)
            finally:
                if app.poll() is None:
                    app.kill()
                if collector.poll() is None:
                    collector.kill()
        if app.returncode or collector.returncode:
            raise RuntimeError(f"target {app.returncode}, VTune {collector.returncode}")
    with stem.with_suffix(".report").open("wb") as log:
        subprocess.run([VT, "-report", "hotspots", "-r", stem, "-group-by", "function", "-format", "csv", "-csv-delimiter", "semicolon", "-report-output", stem.with_suffix(".csv")], stdout=log, stderr=log, check=True)


if __name__ == "__main__":
    mode, name, arg, *directories = sys.argv[1:]
    if mode == "build":
        source = Path(arg).resolve()
        build(name, source, Path(directories[0]).resolve() if directories else source / "build")
    elif mode == "run":
        run(name, arg)
    else:
        raise ValueError(mode)
