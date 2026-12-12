"""Проверить число и конечность координат Box3D, сохранить второй сдвиг. Запуск на стенде."""
import csv
import hashlib
import math
import sys
from pathlib import Path
from zipfile import ZIP_DEFLATED, ZipFile

from editor_parity import SCENES


def verify(scene, poses):
    bodies = sum(line.startswith(b"body ") for line in scene.read_bytes().splitlines())
    frames = poses.splitlines()
    if len(frames) != 600 or not bodies:
        raise ValueError(scene)
    for i, line in enumerate(frames):
        coordinates = line.split()
        if len(coordinates) != 7 * bodies or not all(math.isfinite(float(v)) for v in coordinates):
            raise ValueError(f"{scene.stem}, кадр {i}")
    return bodies


if __name__ == "__main__":
    source, scenes = map(Path, sys.argv[1:3])
    with ZipFile(source / "box3d-shift107.zip", "w", ZIP_DEFLATED, compresslevel=1) as archive:
        rows = csv.writer(sys.stdout, lineterminator="\n")
        rows.writerow(("scene", "shift_m", "bodies", "frames", "sha256"))
        for name in SCENES:
            for directory, shift in (("depth0", 0), ("depth107", 0.107)):
                data = (source / directory / f"box-depth-1-{name}-box.poses").read_bytes()
                count = verify(scenes / f"{name}.txt", data)
                rows.writerow((name, shift, count, 600, hashlib.sha256(data).hexdigest()))
                if shift:
                    archive.writestr(f"b3-{name}.poses", data)
