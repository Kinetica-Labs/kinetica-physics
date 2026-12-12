"""Восстановить целые тройки с занятым соседом и отдельно проверить время стадий."""
import fcntl
import json
import os
from pathlib import Path
from rounds import RUNS, busy, job


def restore(out, fd):
    assert (out / "DONE-KNB").exists()
    for r in range(1, 6):
        for i, s in enumerate(RUNS):
            order = "KNB" if (r + i) % 2 else "BNK"
            def occupied(k):
                rows = [out / f"r{r}-{s}-{a}-{k}.json" for a in order]
                return any(busy(json.loads(p.read_text())) for p in rows)
            if not all(occupied(k) for k in range(5)):
                continue
            attempt = 5
            while True:
                rows = [job(out, f"r{r}-{s}-{a}-{attempt}", s, a, 600, "time", fd) for a in order]
                if not any(map(busy, rows)):
                    break
                attempt += 1
    (out / "RESTORED").touch()


def stages(out, fd):
    out.mkdir(exist_ok=True)
    for r in range(1, 6):
        for i, s in enumerate(("stack-pyr285", "stack-pyr385", "stack-pyr385-j")):
            order = "KN" if (r + i) % 2 else "NK"
            attempt = 0
            while True:
                rows = [job(out, f"r{r}-{s}-{a}-{attempt}", s, a, 180, "stages", fd) for a in order]
                if not any(map(busy, rows)):
                    break
                attempt += 1
    (out / "DONE").touch()


if __name__ == "__main__":
    os.sched_setaffinity(0, {10})
    with open("bin/bench.lock", "a") as guard:
        fcntl.flock(guard, fcntl.LOCK_EX)
        restore(Path("raw/time"), guard.fileno())
        stages(Path("raw/stages"), guard.fileno())
