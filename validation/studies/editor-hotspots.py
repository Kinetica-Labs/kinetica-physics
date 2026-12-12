"""Исключительное процессорное время VTune, мс на один из 600 кадров."""
import csv
import io
import sys
from collections import defaultdict
from pathlib import Path
from zipfile import ZipFile

GROUPS = {
    "GJK": ("kp::gjk::", "kp::closestPoints"),
    "SAT": ("kp::sat::", "kp::findContactAxis", "kp::findFaceAxis", "kp::findSeparatingAxis"),
    "clip": ("kp::clip::", "kp::HullVsHullAlgorithm::clip"),
    "manifold": ("kp::HullVsHullAlgorithm::", "kp::ContactManifold::add", "kp::ManifoldMemory::entryOf",
                 "kp::ManifoldMemory::carryInto", "kp::ContactPatch::", "kp::patchOf", "kp::verticesOnPlane",
                 "kp::(anonymous namespace)::verticesOnPlane"),
    "constraint_setup": ("kp::SoftContact::SoftContact", "kp::SoftContact::takePoints", "kp::MissedContacts::adopt"),
    "pair_finder": ("kp::PairFinder::",),
    "hull_support": ("kp::ConvexHull::support",),
}


def profile(path, contents):
    mode, scene = Path(path).stem.split("-", 1)
    times = defaultdict(float)
    for row in csv.DictReader(io.StringIO(contents.decode("utf-8-sig")), delimiter=";"):
        if row["Module"] != mode + ".exe":
            continue
        name = row["Function"]
        group = next((key for key, names in GROUPS.items() if name.startswith(names)), "other")
        times[group] += float(row["CPU Time"]) * 1000 / 600
    return [scene, mode, *(round(times[key], 4) for key in GROUPS), round(times["other"], 4), round(sum(times.values()), 4)]


def main(source):
    writer = csv.writer(sys.stdout, lineterminator="\n")
    writer.writerow(("scene", "mode", *GROUPS, "other", "target_module_ms_per_frame"))
    if source.is_dir():
        for path in sorted((source / "profile").glob("*.csv")):
            writer.writerow(profile(path, path.read_bytes()))
    else:
        with ZipFile(source) as archive:
            for path in sorted(name for name in archive.namelist() if name.startswith("profile/") and name.endswith(".csv")):
                writer.writerow(profile(path, archive.read(path)))


if __name__ == "__main__":
    main(Path(sys.argv[1]))
