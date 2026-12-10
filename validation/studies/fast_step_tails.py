"""Сводка сохранённых измерений allscenes.ps1. Время в мс, глубина в мм, кадры от нуля."""
import argparse
import csv
import re
import sys
from math import sqrt
from statistics import mean, median, stdev
from zipfile import ZipFile


SCENES = ("editor-scene", "editor-bounded", "heap-8", "heap-27", "heap-64", "heapb-27", "heapb-64")
STAGES = ("separation", "impact", "forces", "motion", "pairs", "contacts", "warm", "joints", "normals", "recheck", "friction", "memory")


def lines(archive, path):
    raw = archive.read(path)
    encoding = "utf-16" if raw.startswith((b"\xff\xfe", b"\xfe\xff")) else "utf-8-sig"
    return raw.decode(encoding).splitlines()


def frame_rows(archive, path, columns):
    rows = [[float(v) for v in line.split()] for line in lines(archive, path)]
    if len(rows) != 600 or any(len(row) != columns for row in rows):
        raise ValueError(f"Неполная серия {path}")
    return rows


def timings(archive, prefix, scene, engine):
    rows = []
    for run in range(1, 4):
        values = lines(archive, f"{prefix}time-{run}-{scene}-{engine}.log")
        summary = next(v for v in values if "медиана" in v)
        m, _, p99, worst, _ = map(float, re.findall(r"\d+\.\d+", summary))
        rows.append((m, p99, worst))
    return rows


def overlap(archive, scene, engine):
    if engine == "box":
        summary = lines(archive, f"b3-{scene}-overlap.txt")[-1]
        if "(кадров 600)" not in summary:
            raise ValueError(summary)
    elif engine in ("sub1", "sub2", "sub4", "local"):
        summary = lines(archive, f"operating/depth-1-{scene}-{engine}.log")[-1]
    else:
        prefix = "horizon/" if engine == "after" else ""
        detail = frame_rows(archive, f"{prefix}detail-1-{scene}-{engine}.detail", 9)
        return max(row[4] for row in detail)
    return float(re.search(r"наибольшее (\d+\.\d+) мм", summary)[1])


def summary(archive, out):
    out.writerow(("scene", "mode", "median_ms", "p99_ms", "maximum_ms", "maximum_mm", "rounds_passing_both_times"))
    for scene in SCENES:
        for mode in ("base", "before", "after", "box", "sub1", "sub2", "sub4", "local", "box-operating"):
            prefix = "operating/" if mode in ("sub1", "sub2", "sub4", "local", "box-operating") else "horizon/"
            engine = "box" if mode == "box-operating" else mode
            rows = timings(archive, prefix, scene, engine)
            box = timings(archive, prefix, scene, "box")
            passed = sum(a[1] <= 1.5*b[1] and a[2] <= 1.5*b[2] for a, b in zip(rows, box))
            m, p99, worst = zip(*rows)
            out.writerow((scene, mode, median(m), median(p99), max(worst), round(overlap(archive, scene, engine), 5), passed))


def tails(archive, out):
    out.writerow(("round", "scene", "mode", "frame", "sum_ms", *STAGES, "discover_ms", "missed_ms", "trials", "substeps", "retries", "depth_mm", "body_a", "body_b", "part_a", "part_b"))
    for run in range(1, 4):
        tail_round(archive, out, run)


def tail_round(archive, out, run):
    for scene in SCENES:
        for engine in ("base", "before", "after"):
            prefix = f"detail{run}/" if run != 1 else ("horizon/" if engine == "after" else "")
            stem = f"{prefix}detail-1-{scene}-{engine}"
            stages = frame_rows(archive, stem + ".stages", 14)
            detail = frame_rows(archive, stem + ".detail", 9)
            for i, (s, d) in enumerate(zip(stages, detail)):
                total = sum(s[:12])
                if total > 20:
                    out.writerow((run, scene, engine, i, round(total, 4), *s[:12], *d[:2], int(d[2]), int(d[3]), int(d[2]-d[3]), d[4], *map(int, d[5:])))


def intervals(archive, out):
    out.writerow(("scene", "metric", "mean_after_over_before", "lower_95", "upper_95"))
    for scene in SCENES:
        before = timings(archive, "horizon/", scene, "before")
        after = timings(archive, "horizon/", scene, "after")
        for i, metric in enumerate(("median", "p99", "maximum")):
            ratios = [a[i] / b[i] for a, b in zip(after, before)]
            centre = mean(ratios)
            radius = 4.30265 * stdev(ratios) / sqrt(len(ratios))  # t(0.975, 2)
            out.writerow((scene, metric, *(round(x, 5) for x in (centre, centre-radius, centre+radius))))


def ordinary(archive, out):
    out.writerow(("scene", "mode", "median_ms", "p99_ms", "maximum_ms", "median_mm", "maximum_mm", "same_depth_frames"))
    for scene in SCENES:
        base = frame_rows(archive, f"detail-1-{scene}-base.detail", 9)
        for mode in ("base", "newbase"):
            prefix = "" if mode == "base" else "ordinary/"
            detail = frame_rows(archive, f"{prefix}detail-1-{scene}-{mode}.detail", 9)
            depths = [row[4] for row in detail]
            matched = sum(row[4] == d for row, d in zip(base, depths))
            m, p99, worst = zip(*timings(archive, "ordinary/", scene, mode))
            out.writerow((scene, mode, median(m), median(p99), max(worst), round(median(depths), 8), max(depths), matched))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("archive")
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument("--tails", dest="report", action="store_const", const=tails, help="все кадры дольше 20 мс в трёх прогонах с наблюдателем")
    modes.add_argument("--intervals", dest="report", action="store_const", const=intervals, help="парный интервал Стьюдента для изменения времени")
    modes.add_argument("--ordinary", dest="report", action="store_const", const=ordinary, help="обычный шаг до и после и сравнение 600 значений глубины")
    parser.set_defaults(report=summary)
    args = parser.parse_args()
    with ZipFile(args.archive) as data:
        args.report(data, csv.writer(sys.stdout, lineterminator="\n"))
