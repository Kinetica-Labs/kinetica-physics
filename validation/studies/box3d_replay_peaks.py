"""Сверка повторной записи cc94431 с теми же программами на кадрах 300–599."""
import argparse
import csv
import hashlib
import io
import json
import math
import tarfile
from dataclasses import dataclass
from pathlib import Path
from statistics import median

from box3d_results import SCENES, check_samples, stamp

ENGINES = ("flush", "box")
ARGS = {"flush": ["realtime", "32", "--box3d"], "box": ["32", "240", "480"]}
K_STAGES = ("separation", "impact", "velocities", "motion", "pairs", "prepare", "warm",
            "joints", "push", "recheck", "relax", "store", "manifolds", "rows")
B_STAGES = ("step", "pairs", "collide", "solve", "setup", "prepare", "velocities", "warm", "push",
            "motion", "relax", "bounce", "store", "transforms", "tree", "islands", "contacts",
            "awake", "recycled", "sat", "sat_hits", "manifolds", "rows")
REGISTERED = (506, 513, 522, 556)


def archive_files(path):
    files = {}
    with tarfile.open(path, "r|gz") as archive:
        for entry in archive:
            if not entry.isfile():
                continue
            name = entry.name.removeprefix("./")
            if name.endswith(("-ours.log", "-ours.csv")):
                continue
            if name in files:
                raise ValueError(f"duplicate entry {name} in {path}")
            files[name] = archive.extractfile(entry).read()
    if files["done.txt"].strip() != b"DONE":
        raise ValueError(f"incomplete {path}")
    return files


def checked(files, stem, ext, meta):
    raw = files[f"{stem}.{ext}"]
    if hashlib.sha256(raw).hexdigest().upper() != meta[f"{ext}_sha"]:
        raise ValueError(f"digest {stem}.{ext}")
    return raw.decode("utf-8-sig")


def step_times(source, engine):
    frames = []
    for row in csv.reader(io.StringIO(source)):
        if row and row[0] == "fp":
            if len(row) != 6 or int(row[1]) != len(frames) or (row[2], row[4]) != ("mxcsr", "step_ms"):
                raise ValueError(f"unexpected timer record {row}")
            if engine == "flush" and int(row[3]) & 0x8040 != 0x8040:
                raise ValueError(f"FTZ/DAZ disabled at {row[1]}")
            frames.append(float(row[5]))
    if len(frames) != 600 or any(not math.isfinite(x) or x <= 0 for x in frames):
        raise ValueError("incomplete frame times")
    return frames


def stage_times(source, engine):
    if engine == "flush":
        rows = [dict(zip(K_STAGES, line.split(), strict=True)) for line in source.splitlines()]
        fields, end = K_STAGES, K_STAGES.index("manifolds")
    else:
        reader = csv.DictReader(io.StringIO(source))
        if reader.fieldnames != ["frame", *B_STAGES]:
            raise ValueError("unknown Box3D stage schema")
        rows = list(reader)
        if any(int(row.pop("frame")) != i for i, row in enumerate(rows)):
            raise ValueError("incomplete Box3D frame indices")
        fields, end = B_STAGES, B_STAGES.index("contacts")
    if len(rows) != 600:
        raise ValueError("incomplete stage trace")
    for row in rows:
        for i, field in enumerate(fields):
            value = float(row[field]) if i < end else int(row[field])
            if not math.isfinite(value) or value < 0:
                raise ValueError(f"invalid {field} {value}")
            row[field] = value
    return rows


def load_run(files, stem, engine, exe):
    meta = json.loads(files[stem + ".json"])
    if (meta["sha"], meta["arguments"], meta["affinity"]) != (exe, ARGS[engine], 8192):
        raise ValueError(f"image, arguments or affinity {stem}")
    check_samples(meta["loads"])
    trace = [line for line in checked(files, stem, "log", meta).splitlines() if line.startswith('{"frame":')]
    if [json.loads(line)["frame"] for line in trace] != list(range(600)):
        raise ValueError(f"incomplete trace {stem}")
    return meta, trace, step_times(checked(files, stem, "csv", meta), engine)


@dataclass
class Runs:
    original: list
    replay: list
    stages: list
    loads: tuple
    scene_sha: str


def runs(old, new, scene, engine, image):
    stem = f"{scene}-{engine}"
    before, trace, original = load_run(old, stem, engine, image)
    after, repeated, replay = load_run(new, stem, engine, image)
    if trace != repeated or before["scene_sha"] != after["scene_sha"]:
        raise ValueError(f"trajectory or scene changed {stem}")
    return Runs(original, replay, stage_times(checked(new, stem, "stages", after), engine),
                (before["loads"], after["loads"]), after["scene_sha"])


def peaks(frames):
    return sorted(range(300, 600), key=lambda i: (-frames[i], i))[:4]


def line(cells):
    return "| " + " | ".join(map(str, cells)) + " |"


def overlaps(old, new):
    return len(set(old).intersection(new))


def ranking_table(data):
    lines = [line(("Сцена", "K, исходные", "K, повтор", "Общие K",
                   "Box3D, исходные", "Box3D, повтор", "Общие Box3D")),
             "|---|---|---|---:|---|---|---:|"]
    for scene in SCENES:
        cells = [scene]
        for trial in data[scene]:
            old, new = peaks(trial.original), peaks(trial.replay)
            cells += [", ".join(map(str, group)) for group in (old, new)] + [overlaps(old, new)]
        lines.append(line(cells))
    return lines


def detailed_tables(ours, box):
    selected = sorted(set(REGISTERED) | set(peaks(ours.replay)) | set(peaks(box.replay)))
    lines = [line(("Кадр", "Четвёрка", "K, исходно", "K, повтор", "Box3D, исходно", "Box3D, повтор")),
             "|---:|---|---:|---:|---:|---:|"]
    for frame in selected:
        kinds = ((REGISTERED, "исходная K"), (peaks(ours.replay), "повтор K"), (peaks(box.replay), "повтор Box3D"))
        label = ", ".join(name for members, name in kinds if frame in members)
        times = (ours.original[frame], ours.replay[frame], box.original[frame], box.replay[frame])
        lines.append(line([frame, label, *(f"{v:.4f}" for v in times)]))
    lines.extend(["", "Стадии повторного запуска на четырёх исходных кадрах K, мс. "
                  "Первое число в ячейке относится к K, второе к Box3D. "
                  "У Box3D поиск объединяет пары широкой фазы и collide. "
                  "Публикация K включает действия до уведомления Memory, включая возможный отскок. "
                  "Отдельные setup, transforms, tree и islands Box3D доступны в CSV.", "",
                  line(("Кадр", "Поиск", "Подготовка", "Скорости", "Тёплый старт",
                        "Коррекция", "Сдвиг", "Релаксация", "Публикация / store")), "|---:|" + "---:|" * 8])
    for frame in REGISTERED:
        k, b = ours.stages[frame], box.stages[frame]
        values = [(k["pairs"], b["pairs"] + b["collide"])]
        values += [(k[s], b[s]) for s in ("prepare", "velocities", "warm", "push", "motion", "relax", "store")]
        lines.append(line([frame, *(f"{v:.4f} / {w:.4f}" for v, w in values)]))
    return lines


def replay_maximum(name, trial, fields):
    frame = peaks(trial.replay)[0]
    typical = {field: median(row[field] for row in trial.stages[300:]) for field in fields}
    current = trial.stages[frame]
    field = max(fields, key=lambda key: current[key] - typical[key])
    return (f"Наибольший поздний кадр {name} в повторе — {frame}, {trial.replay[frame]:.4f} мс "
            f"при медиане окна {median(trial.replay[300:]):.4f} мс. Самая большая прибавка "
            f"относительно медианы каждой стадии пришлась на {field}, "
            f"{typical[field]:.4f} → {current[field]:.4f} мс.")


def evidence_csv(path, data):
    with path.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.writer(stream, lineterminator="\n")
        writer.writerow(["scene", "frame", "k_original_ms", "k_replay_ms", "b_original_ms", "b_replay_ms",
                         *["k_" + s + ("_ms" if i < 12 else "") for i, s in enumerate(K_STAGES)],
                         *["b_" + s + ("_ms" if i < 16 else "") for i, s in enumerate(B_STAGES)]])
        for scene, (k, b) in data.items():
            selected = set(peaks(k.original) + peaks(k.replay) + peaks(b.original) + peaks(b.replay))
            for i in sorted(selected):
                times = (k.original[i], k.replay[i], b.original[i], b.replay[i])
                writer.writerow([scene, i, *times, *(k.stages[i][s] for s in K_STAGES), *(b.stages[i][s] for s in B_STAGES)])


def report(root):
    old, new = (archive_files(root / name) for name in ("probes.tar.gz", "replay-stages.tar.gz"))
    images = json.loads(old["images.json"])
    data = {s: (runs(old, new, s, "flush", images["ours"]), runs(old, new, s, "box", images["box"])) for s in SCENES}
    if any(k.scene_sha != b.scene_sha for k, b in data.values()):
        raise ValueError("different scenes for the two engines")
    k, b = data["stack-pyr385"]
    if set(peaks(k.original)) != set(REGISTERED):
        raise ValueError("registered original peaks do not match input")
    count = overlaps(REGISTERED, peaks(k.replay))
    samples = [s for pair in data.values() for trial in pair for s in trial.loads]
    dt = min(stamp(s["second_utc"]) - stamp(s["first_utc"]) for s in samples) / 1e7
    cpu = [max(s[key][core] for s in samples for key in ("first", "second")) for core in ("12", "13")]
    coincident = [sum(overlaps(peaks(trial.original), peaks(trial.replay)) for trial in column) for column in zip(*data.values())]
    lines = [f"На stack-pyr385 среди четырёх самых долгих поздних кадров повтора воспроизвелись {count} из 4 исходных номеров. "
             f"Прогноз «совпадёт не более одного» {'подтвердился' if count <= 1 else 'не подтвердился'}.", "",
             "Один исходный и один повторный запуск каждого диагностического exe, 16 сцен, 600 кадров, один поток, ядро 13. "
             f"Минимальный интервал между двумя снимками перед запуском составил {dt:.7f} с. Наибольшая нагрузка ядер 12/13 составила {cpu[0]}/{cpu[1]} %. "
             "Для каждого движка все 600 строк следа совпали с его исходным запуском на каждой сцене, всего 19 200 пар строк.", "",
             f"SHA-256 программы K `{images['ours']}`, Box3D `{images['box']}`. "
             "Сверены SHA-256 сцен, журналов, файлов таймера и повторных стадий. K работала с FTZ и DAZ во всех кадрах. "
             "Ранжирование в каждой четвёрке выполнено по убыванию общего времени шага в окне 300–599, при равенстве по номеру кадра.", "",
             *ranking_table(data), "",
             f"По 16 сценам повторились {coincident[0]} из 64 номеров K и {coincident[1]} из 64 номеров Box3D.",
             "", "### Пирамида из 385 кубов", "", "Полное время шага, мс.", "",
             *detailed_tables(k, b), "",
             replay_maximum("K", k, K_STAGES[:12]), "",
             replay_maximum("Box3D", b, [s for s in B_STAGES[:16] if s not in ("step", "solve")]), "",
             "Исходный запуск записал только общее время шага. Стадии показывают цену операций в повторе "
             "с включённым наблюдателем. Причина четырёх исходных пиков остаётся открытой. "
             "Протокол S1 требует пяти попеременных кругов со штатными программами.", "",
             "Все зарегистрированные стадии и счётчики по объединению четырёх выборок каждой сцены сохранены в [CSV](replay-peaks.csv)."]
    out = root / "tables"
    out.mkdir(exist_ok=True)
    (out / "replay-peaks.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    evidence_csv(out / "replay-peaks.csv", data)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path, help="каталог с probes.tar.gz и replay-stages.tar.gz")
    report(parser.parse_args().root)
