"""Один диагностический круг для каждой ревизии площадок, 16 сцен по 600 кадров."""
import argparse
import csv
import hashlib
import math
import re
import shutil
import tarfile
import tempfile
from dataclasses import dataclass
from pathlib import Path, PureWindowsPath
from statistics import mean

from box3d_phase_results import summarize
from box3d_probe_results import digest
from box3d_results import BOX, SCENES, read_text, rounds

BASE = "bf24ca6"
BEFORE = {"a592312": "e14cbd2", "b4ee952": "a592312", "b1afa2f": "b4ee952"}
HEAD = "frame patches rows wide_patches scalar_patches recycled".split()
EMPTY = "empty empty_again empty_then_points recycled_empty".split()
SCHEDULE = HEAD + EMPTY + ["reused_schedule"]
GAPS = SCHEDULE + ["world_points_ms"]
FIELDS = {BASE: HEAD, "e14cbd2": HEAD + EMPTY, "a592312": SCHEDULE, "b4ee952": GAPS, "b1afa2f": GAPS}
PYRAMIDS = ("stack-pyr385", "stack-pyr385-j")
STACKS = ("stack-pyr140", "stack-pyr285", "stack-pyr385", "stack-towers200")


def extract(root, revision, folder, sources):
    archive = root / revision / "stages.tar.gz"
    folder.mkdir()
    with tarfile.open(archive) as tar:
        tar.extractall(folder, filter="data")
    if read_text(folder / "stages/done.txt").strip() != "DONE":
        raise ValueError(f"{revision}: incomplete diagnostic round")
    source = read_text(folder / "archive.sha256").strip()
    if not re.fullmatch(r"[0-9A-F]{64}", source):
        raise ValueError(f"{revision}: invalid source digest")
    if sources:
        names = (f"{revision}-stand.tgz", f"{revision}-isolated.tar.gz")
        snapshots = [sources / name for name in names if (sources / name).is_file()]
        if not any(digest(p) == source for p in snapshots):
            raise ValueError(f"{revision}: local transfer disagrees with archive.sha256")
    return digest(archive), source


def packing(path, revision):
    reader = csv.DictReader(read_text(path).splitlines())
    if reader.fieldnames != FIELDS[revision]:
        raise ValueError(f"unexpected packing schema {path}: {reader.fieldnames}")
    rows = []
    for i, fields in enumerate(reader):
        row = {k: (float(v) if k == "world_points_ms" else int(v)) for k, v in fields.items()}
        if (row["frame"] != i or any(not math.isfinite(v) or v < 0 for v in row.values())
                or row["wide_patches"] + row["scalar_patches"] != row["patches"]
                or row["recycled"] > row["patches"] or row.get("reused_schedule", 0) not in (0, 1)):
            raise ValueError(f"invalid packing counts {path}: frame {i}")
        rows.append(row)
    if len(rows) != 600 or rows[0].get("reused_schedule", 0):
        raise ValueError(f"incomplete packing log or reused initial graph: {path}")
    return rows


def stage_samples(path):
    samples = [list(map(float, line.split())) for line in read_text(path).splitlines()]
    if len(samples) != 600 or any(len(row) != 14 or any(not math.isfinite(v) or v < 0 for v in row) for row in samples):
        raise ValueError(f"invalid stage log: {path}")
    return samples


def native(path):
    text = read_text(path)
    answers = []
    for name in ("поиск пар", "точки контакта", "подготовка пар"):
        matches = re.findall(rf"^стадия Box3D\s+{name}\s+([\d.]+) мс на кадр", text, re.M)
        if len(matches) != 1:
            raise ValueError(f"missing or duplicate {name}: {path}")
        answers.append(float(matches[0]))
    return answers[2], sum(answers)


def trace(path):
    lines = [line for line in read_text(path).splitlines() if line.startswith('{"frame":')]
    return hashlib.sha256("\n".join(lines).encode()).hexdigest()


@dataclass
class Scene:
    prepare: list
    search_prepare: list
    reused: int
    world_points: list
    box_prepare: float
    box_search_prepare: float
    frames: tuple
    loads: tuple
    traces: tuple


def samples(folder, revision, name, runs):
    base = folder / "stages"
    ours = base / f"1-{name}-ours"
    box = base / f"1-{name}-box"
    metadata = [runs[name, engine, 1][3] for engine in ("ours", "box")]
    if PureWindowsPath(metadata[0]["exe"]).parent.parent.name != revision:
        raise ValueError(f"wrong candidate path: {metadata[0]['exe']}")
    cells = packing(ours.with_suffix(".packing"), revision)
    stages = stage_samples(ours.with_suffix(".stages"))
    prep = [row[5] for row in stages]
    combined = [row[4] + row[5] for row in stages]
    box_prep, box_combined = native(box.with_suffix(".log"))
    return Scene(prep, combined, sum(row.get("reused_schedule", 0) for row in cells),
                 [row["world_points_ms"] for row in cells if "world_points_ms" in row],
                 box_prep, box_combined, tuple(runs[name, engine, 1][0] for engine in ("ours", "box")),
                 tuple(meta["loads"] for meta in metadata), tuple(trace(p.with_suffix(".log")) for p in (ours, box)))


@dataclass
class Revision:
    name: str
    archive_sha: str
    source_sha: str
    images: dict
    inputs: dict
    scenes: dict


def read_revision(root, revision, directory, sources):
    folder = directory / revision
    archive, source = extract(root, revision, folder, sources)
    images, inputs = {"box": BOX}, {}
    runs = rounds(folder, "stages", SCENES, 1, images, inputs)
    scenes = {name: samples(folder, revision, name, runs) for name in SCENES}
    return Revision(revision, archive, source, images, inputs, scenes)


def row(values):
    return "| " + " | ".join(map(str, values)) + " |"


def percentile(values, p):
    return sorted(values)[len(values) * p // 100]


def milliseconds(values):
    return " / ".join(f"{v:.4f}" for v in values)


def load_pair(load):
    return " → ".join(f"{load[t]['12']}/{load[t]['13']}" for t in ("first", "second"))


def reduced(before, after):
    if before <= 0:
        raise ValueError("zero comparison denominator")
    return 100 * (before - after) / before


def measurements(candidate, a, b):
    prep = [milliseconds([mean(s.prepare), percentile(s.prepare, 50)]) for s in (a, b)]
    box = milliseconds([a.box_prepare, b.box_prepare])
    if candidate == "a592312":
        return [f"{b.reused}/{len(b.prepare)} ({100*b.reused/len(b.prepare):.2f}%)", *prep, box,
                f"{reduced(mean(a.prepare), mean(b.prepare)):.2f}%"]
    if candidate == "b1afa2f":
        return [*prep, box, f"{reduced(percentile(a.prepare, 50), percentile(b.prepare, 50)):.2f}%"]
    output = b.world_points
    return [milliseconds(mean(s.search_prepare) for s in (a, b)),
            milliseconds([a.box_search_prepare, b.box_search_prepare]),
            f"{reduced(mean(a.search_prepare), mean(b.search_prepare)):.2f}%",
            milliseconds([mean(output), percentile(output, 50), percentile(output, 99), max(output)]),
            f"{mean(b.search_prepare) + mean(output):.4f}"]


def predictions(first, second):
    results = []
    if second.name == "a592312":
        for scene in STACKS:
            s = second.scenes[scene]
            results.append((scene + " — прежнее расписание ≥95% кадров", 100*s.reused >= 95*len(s.prepare)))
    for scene in PYRAMIDS:
        a, b = first.scenes[scene], second.scenes[scene]
        if second.name == "a592312":
            before, after, threshold, label = mean(a.prepare), mean(b.prepare), 10, "среднего времени подготовки"
        elif second.name == "b4ee952":
            before, after, threshold, label = mean(a.search_prepare), mean(b.search_prepare), 10, "среднего времени поиска и подготовки"
        else:
            before, after, threshold, label = percentile(a.prepare, 50), percentile(b.prepare, 50), 8, "медианы времени подготовки"
        results.append((f"{scene} — снижение {label} ≥{threshold}%", reduced(before, after) >= threshold))
    return ["- " + label + (" — да" if ok else " — нет") for label, ok in results]


def comparison(first, second):
    if first.inputs != second.inputs or first.images["box"] != second.images["box"]:
        raise ValueError("scene files or reference image changed")
    headers = {"a592312": ["Повтор расписания, кадры", "K до, среднее / медиана", "K после, среднее / медиана",
                            "Box3D, среднее до / после", "Снижение среднего K"],
               "b4ee952": ["K поиск + подготовка, до / после", "Box3D поиск + подготовка, до / после", "Снижение у K",
                            "K выдача точек, среднее / медиана / p99 / max", "K после с выдачей, среднее"],
               "b1afa2f": ["K до, среднее / медиана", "K после, среднее / медиана", "Box3D, среднее до / после",
                            "Снижение медианы K"]}
    head = ["Сцена", *headers[second.name]]
    lines = ["# Подготовка и перенос площадок", "", f"Исходная ревизия `{first.name}`, следующая `{second.name}`. "
             "Один диагностический круг по 600 кадров 0–599 на сцену и программу, один поток, ядро 13. "
             "Время стадий в мс. Каждое значение Box3D взято из круга указанной сборки. "
             "Для стадий Box3D исполнитель напечатал средние с тремя знаками. Медиана и p99 по 600 отсчётам "
             "соответствуют 301-му и 595-му значениям упорядоченного ряда.", "", *predictions(first, second),
             "", row(head), row(["---"] + ["---:"]*(len(head)-1))]
    for scene in SCENES:
        lines.append(row([scene, *measurements(second.name, first.scenes[scene], second.scenes[scene])]))
    if second.name == "b4ee952":
        lines += ["", "Цена выдачи охватывает вызов contactPairs(world) после шага для всех пар. "
                  "Время чтения счётчиков после возврата из вызова сюда не входит. В исходной сборке "
                  "мировые точки заполнялись во время шага, отдельный таймер вызова отсутствовал."]
    return lines


def provenance(first, second):
    lines = ["", "## Проверка исходных измерений", "",
             row(["Ревизия", "SHA-256 программы K", "SHA-256 переданных исходников", "SHA-256 архива стадий"]),
             "|---|---|---|---|"]
    for r in (first, second):
        lines.append(row([r.name, r.images["ours"], r.source_sha, r.archive_sha]))
    lines += ["", f"Обе серии использовали Box3D `{BOX}`. Полные времена диагностического кадра приведены "
              "в порядке медиана / p99 / максимум, мс. В последних двух столбцах сверены все строки напечатанного физического следа.",
              "", row(["Сцена", "K до", "Box3D рядом", "K после", "Box3D рядом", "Кадров K до / после",
                       "След K совпал", "След Box3D совпал"]), "|---|---:|---:|---:|---:|---:|---|---|"]
    for scene in SCENES:
        a, b = first.scenes[scene], second.scenes[scene]
        lines.append(row([scene, *(milliseconds(t) for t in (*a.frames, *b.frames)),
                          f"{len(a.prepare)} / {len(b.prepare)}", *("да" if x == y else "нет" for x, y in zip(a.traces, b.traces))]))
    lines += ["", "Нагрузка ядер 12/13, % при первом → втором снимке.", "",
              row(["Сцена", "K до", "Box3D рядом", "K после", "Box3D рядом"]), "|---|---|---|---|---|"]
    for scene in SCENES:
        lines.append(row([scene, *(load_pair(v) for s in (first, second) for v in s.scenes[scene].loads)]))
    return lines


def render(root, candidate, native_probe, sources):
    out = root / candidate / "tables"
    with tempfile.TemporaryDirectory(dir=root) as work:
        temp = Path(work)
        if candidate == BASE:
            if native_probe is None:
                raise ValueError("--native-probe is required for the native manifold and row counts")
            read_revision(root, candidate, temp, sources)
            tables = temp / candidate / "tables"
            original = read_text(tables / "phases.md").splitlines()
            summarize(temp / candidate, native_probe)
            if original != read_text(tables / "phases.md").splitlines():
                raise ValueError(f"{candidate}: reproduced stage means differ from the archived table")
            out.mkdir(exist_ok=True)
            for name in ("phases.md", "packing.md", "search-counts.md"):
                shutil.copyfile(tables / name, out / name)
            return
        first, second = [read_revision(root, rev, temp, sources) for rev in (BEFORE[candidate], candidate)]
        lines = comparison(first, second) + provenance(first, second)
        lines += ["", "Стадии и выдача мировых точек измерены с наблюдателем. Вывод по порогам S1 требует пяти парных кругов без него."]
        out.mkdir(exist_ok=True)
        (out / "slots.md").write_text("\n".join(lines) + "\n", encoding="utf-8")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path, help="каталог raw/box3d-mode")
    parser.add_argument("candidate", choices=(BASE, *BEFORE))
    parser.add_argument("--native-probe", type=Path, help="каталог проверки числа площадок и точек Box3D")
    parser.add_argument("--source-archives", type=Path, help="сверить archive.sha256 с локальными архивами передачи")
    args = parser.parse_args()
    render(args.root, args.candidate, args.native_probe, args.source_archives)
