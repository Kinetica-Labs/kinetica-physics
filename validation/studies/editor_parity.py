"""Попеременные круги на семи сценах и независимые записи геометрии за 600 кадров."""
import argparse
import csv
import re
import sys
from math import isfinite, sqrt
from pathlib import Path
from statistics import mean, median, stdev
from zipfile import ZipFile

SCENES = ("editor-scene", "editor-bounded", "heap-8", "heap-27", "heap-64", "heapb-27", "heapb-64")
SERIES = {"primary": ("paired", ("previous", "prepared", "after", "box"), 3),
          "witness": ("witness-paired", ("previous", "after", "witness", "box"), 3),
          "swept": ("swept-paired", ("finalist", "swept", "box"), 3),
          "reference": ("reference", ("base", "before", "chosen", "box"), 3),
          "confirm": ("confirmation", ("finalist", "box"), 10)}
T95 = {3: 4.3026527297, 10: 2.2621571628}
METRICS = ("p50", "p99", "max")
STAGES = ("separation", "impact", "forces", "motion", "pairs", "contacts", "warm",
          "joints", "normals", "recheck", "friction", "memory")


class Samples:
    def __init__(self, source, series="primary"):
        self.folder, self.modes, self.count = SERIES[series]
        self.rounds = range(1, self.count + 1)
        self.source = Path(source)
        self.zip = ZipFile(source) if not self.source.is_dir() else None

    def lines(self, path):
        raw = self.zip.read(path) if self.zip else (self.source / path).read_bytes()
        return raw.decode("utf-16" if raw.startswith((b"\xff\xfe", b"\xfe\xff")) else "utf-8-sig").splitlines()

    def frames(self, path, columns):
        rows = [list(map(float, line.split())) for line in self.lines(path)]
        if len(rows) != 600 or any(len(row) != columns or not all(map(isfinite, row)) for row in rows):
            raise ValueError(f"Неполная запись {path}")
        return rows

    def depth(self, path):
        rows = self.lines(path)
        if not any("кадров 600" in line for line in rows):
            raise ValueError(f"600 кадров не подтверждены: {path}")
        return float(re.search(r"наибольшее (\d+\.\d+) мм", rows[-1])[1])


def paired(data):
    rows = {}
    for line in data.lines(f"{data.folder}/time-load.txt"):
        r, scene, mode, load = line.split()
        core, sibling = map(int, load.split("/"))
        if not 0 <= core <= 25 or not 0 <= sibling <= 60:
            raise ValueError(line)
        log = data.lines(f"{data.folder}/time-{r}-{scene}-{mode}.log")
        if not any("кадров 600" in row for row in log):
            raise ValueError(f"600 кадров не подтверждены: {scene}, {mode}")
        summary = next(row for row in log if "медиана" in row)
        p50, _, p99, maximum, _ = map(float, re.findall(r"\d+\.\d+", summary))
        key = (scene, mode, int(r))
        if key in rows:
            raise ValueError(f"Повторная строка {key}")
        rows[key] = (p50, p99, maximum, core, sibling)
    expected = {(s, m, r) for s in SCENES for m in data.modes for r in data.rounds}
    if rows.keys() != expected:
        raise ValueError(f"Нет результатов {expected - rows.keys()}")
    return rows


def depths(data, scene, mode):
    if mode == "chosen":
        return depths(data, scene, data.lines("chosen.txt")[0].strip())
    if mode in ("base", "before"):
        return [data.depth(f"reference-depth-{shift}/depth-1-{scene}-{mode}.log") for shift in ("0", "0.107")]
    if mode == "swept":
        values = [max(r[4] for r in data.frames(f"swept0/detail-1-{scene}-swept.detail", 9))]
        return values + [data.depth(f"swept107/depth-1-{scene}-swept.log")]
    if mode == "finalist":
        return [data.depth(f"final-depth-{shift}/depth-1-{scene}-finalist.log") for shift in ("0", "0.107")]
    values = []
    for folder in ("depth0", "depth107"):
        if mode == "witness" and folder == "depth0":
            values.append(max(row[4] for row in data.frames(f"witness0/detail-1-{scene}-witness.detail", 9)))
            continue
        if mode == "witness":
            path = f"witness107/depth-1-{scene}-witness.log"
        elif mode == "box":
            path = f"{folder}/box-depth-1-{scene}-box.overlap"
        elif folder == "depth0":
            path = f"ablation/{scene}-before.detail" if mode == "previous" else f"detail/detail-1-{scene}-{mode}.detail"
            values.append(max(row[4] for row in data.frames(path, 9)))
            continue
        else:
            path = f"{folder}/depth-1-{scene}-{mode}.log"
        values.append(data.depth(path))
    return values


def runs(data, out):
    out.writerow(("scene", "mode", "round", "p50_ms", "p99_ms", "max_ms", "core13_pct", "core12_pct"))
    for (scene, mode, r), values in sorted(paired(data).items()):
        out.writerow((scene, mode, r, *values))


def summary(data, out):
    rows = paired(data)
    out.writerow(("scene", "mode", "p50_ms", "p99_ms", "max_ms", "depth0_mm", "depth107_mm"))
    for s in SCENES:
        for m in data.modes:
            a = [rows[s,m,r] for r in data.rounds]
            out.writerow((s, m, round(median(v[0] for v in a), 4), round(median(v[1] for v in a), 4), max(v[2] for v in a),
                          *(round(x, 5) for x in depths(data, s, m))))


def intervals(data, out):
    rows = paired(data)
    out.writerow(("scene", "mode", "reference", "metric", "mean_ratio", "lower95", "upper95"))
    for s in SCENES:
        for m in data.modes[:-1]:
            for ref in ("box", *data.modes[:-2]):
                if m == ref:
                    continue
                for i, metric in enumerate(METRICS):
                    ratios = [rows[s,m,r][i] / rows[s,ref,r][i] for r in data.rounds]
                    centre, radius = mean(ratios), T95[data.count] * stdev(ratios) / sqrt(data.count)
                    out.writerow((s, m, ref, metric, *(round(v, 5) for v in (centre, centre-radius, centre+radius))))


def traces(data, scene):
    for mode in ("before", "noact", *data.modes[1:-1]):
        prefix = f"ablation/{scene}-{mode}" if mode in ("before","noact") else f"detail/detail-1-{scene}-{mode}"
        if mode == "witness":
            prefix = f"witness0/detail-1-{scene}-witness"
        if mode == "swept":
            prefix = f"swept0/detail-1-{scene}-swept"
        yield mode, data.frames(prefix+".stages",14), data.frames(prefix+".detail",9)


def slow(data, out):
    out.writerow(("scene", "mode", "frame", "total_ms", *STAGES, "discover_ms", "late_ms", "trials", "accepted", "depth_mm"))
    for scene in SCENES:
        for mode, stages, details in traces(data, scene):
            for i, (stage, detail) in enumerate(zip(stages, details)):
                total = sum(stage[:12])
                if total > 20:
                    out.writerow((scene,mode,i,round(total,4),*stage[:12],*detail[:5]))


def stage_summary(data, out):
    out.writerow(("scene", "mode", "frames_over_20ms", "retries", "mean_worst_6_total_ms",
                  *("mean_worst_6_"+name+"_ms" for name in STAGES), "p99_pairs_contacts_ms", "max_pairs_contacts_ms"))
    for scene in SCENES:
        for mode, stages, details in traces(data, scene):
            totals = [sum(row[:12]) for row in stages]
            slowest = sorted(range(600), key=totals.__getitem__)[-6:]
            geometry = sorted(row[4]+row[5] for row in stages)
            parts = (mean(stages[i][k] for i in slowest) for k in range(12))
            out.writerow((scene, mode, sum(x>20 for x in totals), int(sum(r[2]-r[3] for r in details)),
                          round(mean(totals[i] for i in slowest),4), *(round(t,4) for t in parts),
                          round(geometry[594],4), round(geometry[-1],4)))


def stage_limits(data, out):
    out.writerow(("scene", "mode", "components", "p50_ms", "p99_ms", "max_ms"))
    # Сначала убираем измеренные стадии из каждого кадра, затем сортируем 600 сумм.
    groups = {"all": set(STAGES), "all_except_normals": set(STAGES) - {"normals"},
              "all_except_pairs": set(STAGES) - {"pairs"}, "pairs": {"pairs"},
              "pairs_contacts": {"pairs", "contacts"}}
    for scene in SCENES:
        for mode, stages, _ in traces(data, scene):
            for label, components in groups.items():
                indices = [i for i, name in enumerate(STAGES) if name in components]
                times = sorted(sum(row[i] for i in indices) for row in stages)
                out.writerow((scene, mode, label, *(round(times[i], 4) for i in (300, 594, 599))))


def box_profile(data, out):
    out.writerow(("scene", "shift_m", "pairs_ms", "contacts_ms", "solver_ms", "frame_ms",
                  "contacts", "updated", "recycled", "axis_searches", "cached_axes"))
    for scene in SCENES:
        for folder, shift in (("depth0", 0), ("depth107", 0.107)):
            rows = data.lines(f"{folder}/box-depth-1-{scene}-box.log")
            if not any("кадров 600" in row for row in rows):
                raise ValueError(scene)
            stage = dict(re.findall(r"стадия Box3D\s+(.+?)\s+([\d.]+) мс на кадр", "\n".join(rows)))
            counters = next(row for row in rows if row.startswith("счётчики Box3D за кадр"))
            counts = re.findall(r"\b\d+\b", counters)
            if len(counts) != 5:
                raise ValueError(counters)
            out.writerow((scene, shift, *(stage[k] for k in ("поиск пар", "точки контакта", "решатель", "кадр")), *counts))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source")
    parser.add_argument("--series", choices=SERIES, default="primary")
    parser.add_argument("--report", choices=("summary","intervals","slow","runs","stages","limits","box"), default="summary")
    args = parser.parse_args()
    {"summary":summary, "intervals":intervals, "slow":slow, "runs":runs, "stages":stage_summary, "limits":stage_limits, "box":box_profile}[args.report](Samples(args.source, args.series), csv.writer(sys.stdout, lineterminator="\n"))
