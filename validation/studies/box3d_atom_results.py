"""Два источника входных состояний, две кучи, пять парных кругов. Время во входных файлах в мс."""
import argparse
import csv
import hashlib
import io
import json
import math
import re
import struct
import tarfile
from dataclasses import dataclass
from pathlib import Path, PureWindowsPath
from statistics import mean, stdev

from box3d_replay_peaks import stage_times, step_times
from box3d_results import BOX, LIMITS, SCENES as FORMAL_SCENES, TIME, cell, check_samples, read_text, stamp

SCENES = ("heap-64", "heapb-64")
ENGINES = ("ours", "box")
ROUNDS = range(1, 6)
FRAMES = 600
SUBSTEPS = 32
ARGS = {"ours": ["realtime", "32", "--box3d"], "box": ["32", "240", "480"]}
# Снимки первоначального опыта. Хэш каталога считается по отсортированным именам и двоичным SHA файлов.
SOURCE_SHA = "E225C99E109BE1BE3D507477B9C3E3A4808CE9D2A942C0C7C72AB4A15FCD424D"
RUNS_SHA = "958B8D192F7AADFBFAB17A0E1885824A226D5FD70C4EEC2A57F10EB94E21366A"
TIME_SHA = "298B3A772F0EE70D7D4DAD9A1D0698198AA0A2CD6BC2FAFFEABE67A878EF173C"
CONTROL_K = "DEB2874812D8D1E113EBAD6DE66C7E38B1B1FD7BED071FB7D5C3AE3F40C4D34B"
NATIVE_LIB = "7C532E75113D7290451D80BA4A8A77361A4646F24C59295AE82CC3B46ECBF340"
SOURCES = {"ours.cpp": "46DA687B8343A70A1059A2FF2F4C7DB88D9EA8BC70E4A945B7FD1A07F7E6FDDE",
           "box3d.cpp": "DF1D82CFB383A555F48C4D3692152380622B010330301D6695D79887A15E4B56"}
HEADERS = ("AtomStateStream.h", "AtomKinetica.h", "AtomBox3D.h")
ERRORS = {"position_error_m": 2e-5, "rotation_error": 2e-6,
          "velocity_error_m_s": 2e-4, "spin_error_rad_s": 2e-4}
CLOCK = ("frame", "restore_ms", "step_ms", *ERRORS)
PACK = ("frame", "patches", "rows", "wide_patches", "scalar_patches", "recycled")
GROUPS = {"search": ("Поиск и построение либо перенос", "кадр"),
          "prepare": ("Подготовка, раскраска и пакеты", "положительный контакт"),
          "warm": ("Тёплый старт", "геометрическая строка × подшаг"),
          "push": ("Нормали с поправкой", "геометрическая строка × подшаг"),
          "relax": ("Релаксация нормалей и трение", "геометрическая строка × подшаг"),
          "velocities": ("Скорости тел", "движущееся тело × подшаг"),
          "motion": ("Положение тел", "движущееся тело × подшаг"),
          "publish": ("Импульсы, позы, отскок и завершение", "кадр")}
COUNT_NAMES = {"ours": ("patches", "rows", "recycled", "wide_patches", "scalar_patches"),
               "box": ("contacts", "awake", "recycled", "sat", "sat_hits", "manifolds", "rows")}


def sha(raw):
    return hashlib.sha256(raw).hexdigest().upper()


def cells(values):
    return "| " + " | ".join(map(str, values)) + " |"


def header(*names):
    return [cells(names), cells(["---"] + ["---:"]*(len(names)-1))]


def bounds(numbers):
    if len(numbers) != len(ROUNDS):
        raise ValueError("five paired rounds required")
    if any(x is None for x in numbers):
        return None
    centre = mean(numbers)
    margin = 2.776 * stdev(numbers) / math.sqrt(len(numbers))
    return centre, centre-margin, centre+margin


def show(numbers, digits=3):
    interval = bounds(numbers)
    if interval is None:
        return "—"
    a, l, u = interval
    return f"{a:.{digits}f} [{l:.{digits}f}, {u:.{digits}f}]"


def source_field(meta, key):
    value = meta.get(key)
    if not isinstance(value, str) or not re.fullmatch(r"[0-9A-Fa-f]{64}", value):
        raise ValueError(f"invalid SHA-256 field {key}")
    return value.upper()


def launch(meta, expected, stem):
    if any(meta.get(key) != value for key, value in expected.items()):
        raise ValueError(f"configuration mismatch: {stem}")
    check_samples(meta["loads"])
    if not stamp(meta["loads"]["second_utc"]) <= stamp(meta["start_utc"]) < stamp(meta["end_utc"]):
        raise ValueError(f"load samples or launch timestamps out of order: {stem}")


def trace(log):
    lines = [line for line in log.splitlines() if line.startswith('{"frame":')]
    if [json.loads(line)["frame"] for line in lines] != list(range(FRAMES)):
        raise ValueError("TRACE must contain frames 0 through 599")
    # Время зависит от прогона. Финальная LF относится к канонической подписи только строк TRACE.
    return sha(("\n".join(lines)+"\n").encode("utf-8"))


def reference_files(path):
    names = {f"time/{r}-{s}-{p}.{tag}" for s in FORMAL_SCENES for p in ENGINES
             for r in ROUNDS for tag in ("json", "ok", "log")}
    if path.is_dir():
        base = path if (path/"time").is_dir() else path.parent
        files = {name: (base/name).read_bytes() for name in names}
    else:
        if sha(path.read_bytes()) != RUNS_SHA:
            raise ValueError(f"wrong a378c2e formal archive: {path}")
        files = {}
        with tarfile.open(path, "r|gz") as archive:
            for member in archive:
                name = member.name.removeprefix("./")
                if name in names:
                    if name in files or not member.isfile():
                        raise ValueError(f"duplicate or nonregular formal record: {name}")
                    files[name] = archive.extractfile(member).read()
    if names != files.keys():
        raise ValueError("incomplete a378c2e formal control")
    packed = b"".join(name.encode("ascii")+b"\0"+hashlib.sha256(files[name]).digest() for name in sorted(names))
    if sha(packed) != TIME_SHA:
        raise ValueError("a378c2e formal files differ from the frozen time directory")
    return files


def reference(path):
    files, controls, metrics = reference_files(path), {}, {}
    for i, scene in enumerate(FORMAL_SCENES):
        for circle in ROUNDS:
            for j, program in enumerate(ENGINES):
                stem = f"time/{circle}-{scene}-{program}"
                meta = json.loads(files[stem+".json"])
                expected = dict(scene=scene, program=program, round=circle, position=(i+circle-1+j)%2, phase="time",
                                protocol=9, exit=0, mask=8192, threads=1, frames=FRAMES, arguments=ARGS[program],
                                exe_sha=CONTROL_K if program=="ours" else BOX)
                launch(meta, expected, stem)
                raw = files[stem+".log"]
                if sha(raw) != files[stem+".ok"].decode("ascii").strip():
                    raise ValueError(f"formal log receipt differs: {stem}")
                log = raw.decode("utf-8-sig")
                matches = TIME.findall(log)
                if len(matches) != 1:
                    raise ValueError(f"incomplete formal timing: {stem}")
                m = tuple(map(float, matches[0]))
                if not 0 < m[0] <= m[1] <= m[2]:
                    raise ValueError(f"invalid formal timings: {stem}")
                metrics[scene, circle, program] = m
                if scene in SCENES and circle==1:
                    controls[scene, program] = (meta, trace(log))
    return controls, formal_table(metrics)


def formal_table(metric):
    table = header("Сцена", "Медиана", "p99", "Максимум")
    failures = [0, 0, 0]
    for s in FORMAL_SCENES:
        columns = []
        for i, limit in enumerate(LIMITS):
            value = bounds([metric[s, r, "ours"][i]/metric[s, r, "box"][i] for r in ROUNDS])
            failures[i] += value[2] > limit
            columns.append(cell(value))
        table.append(cells([s, *columns]))
    return ["## S1 на полных естественных траекториях, первоначальный опыт a378c2e", "",
            f"Пять парных кругов, 600 кадров, ядро 13. Верхняя граница 95 % интервала превысила "
            f"1,00 на {failures[0]}/16 медиан, 1,25 на {failures[1]}/16 p99 и 1,50 на {failures[2]}/16 максимумов. "
            f"SHA-256 архива `{RUNS_SHA}`, 480 файлов time — `{TIME_SHA}`.", "", *table]


def verified(stem, tag, checks):
    raw = stem.with_suffix("." + tag).read_bytes()
    if sha(raw) != source_field(checks, tag):
        raise ValueError(f"digest mismatch {stem}.{tag}")
    if raw.startswith((b"\xff\xfe", b"\xfe\xff")):
        return raw.decode("utf-16")
    return raw.decode("utf-8-sig")


def rows(text, fields, counts=False):
    reader = csv.DictReader(io.StringIO(text))
    if tuple(reader.fieldnames or ()) != fields:
        raise ValueError(f"schema {reader.fieldnames}, expected {fields}")
    result = []
    for i, row in enumerate(reader):
        converted = {k: (int(v) if counts or k == "frame" else float(v)) for k, v in row.items()}
        if converted["frame"] != i or any(not math.isfinite(v) or v < 0 for v in converted.values()):
            raise ValueError(f"invalid record at {i}")
        result.append(converted)
    if len(result) != FRAMES:
        raise ValueError(f"expected {FRAMES} frames, got {len(result)}")
    return result


# Две зафиксированные входные сцены содержат 65 тел в порядке исходного файла, включая неподвижный пол.
BODY_COUNT = 65
WIRE_FIELDS = ("px", "py", "pz", "qw", "qx", "qy", "qz", "vx", "vy", "vz", "wx", "wy", "wz")
WIRE = struct.Struct("<13f")
BITS = struct.Struct("<13I")


def body_values(raw, layout):
    offset = 16
    for frame in range(FRAMES):
        if struct.unpack_from("<I", raw, offset)[0] != frame:
            raise ValueError(f"KPSTATE1 frame marker differs at {frame}")
        offset += 4
        end = offset + BODY_COUNT*layout.size
        yield from layout.iter_unpack(memoryview(raw)[offset:end])
        offset = end


class States:
    def __init__(self):
        self.raw = {}
        self.comparisons = {}

    def read(self, path, digest):
        raw = path.read_bytes()
        if sha(raw) != digest:
            raise ValueError(f"KPSTATE1 digest differs: {path}")
        if digest not in self.raw:
            expected_size = 16+FRAMES*(4+BODY_COUNT*WIRE.size)
            if len(raw) != expected_size or struct.unpack_from("<8sII", raw) != (b"KPSTATE1", BODY_COUNT, FRAMES):
                raise ValueError(f"KPSTATE1 shape or byte length differs: {path}")
            for i, v in enumerate(body_values(raw, WIRE)):
                if not all(map(math.isfinite, v)) or abs(1-sum(x*x for x in v[3:7])) > 1e-5:
                    raise ValueError(f"KPSTATE1 nonfinite value or invalid quaternion: {path}, body record {i}")
            self.raw[digest] = raw
        return digest

    def compare(self, left, right):
        pair = (left, right)
        if pair not in self.comparisons:
            self.comparisons[pair] = compare_states(self.raw[left], self.raw[right])
        return self.comparisons[pair]


def compare_states(a, b):
    changed, zero = [0]*13, [0]*13
    byte_count, bit_count, flipped_q = 0, 0, 0
    maximum = [0.0]*4
    if a != b:
        raw = zip(body_values(a, BITS), body_values(b, BITS), strict=True)
        for u, v in raw:
            if u == v:
                continue
            for i, (x, y) in enumerate(zip(u, v)):
                if x != y:
                    changed[i] += 1
                    zero[i] += (x | y) == (1 << 31) and (x & y) == 0
                    xor = x ^ y
                    bit_count += xor.bit_count()
                    byte_count += sum(bool(xor & mask) for mask in (255, 65280, 16711680, 4278190080))
            flipped_q += all(x ^ y == 1 << 31 for x, y in zip(u[3:7], v[3:7]))
            x, y = WIRE.unpack(BITS.pack(*u)), WIRE.unpack(BITS.pack(*v))
            distances = (math.dist(x[:3], y[:3]), min(math.dist(x[3:7], y[3:7]), math.dist(x[3:7], [-z for z in y[3:7]])),
                         math.dist(x[7:10], y[7:10]), math.dist(x[10:], y[10:]))
            maximum = list(map(max, maximum, distances))
    return changed, zero, byte_count, bit_count, flipped_q, maximum


def image_receipt(root, source_sha):
    if read_text(root/"records-complete.txt").strip() != "44 RECEIPTS":
        raise ValueError("incomplete set of capture and replay receipts")
    path = root/"images.json"
    images = json.loads(read_text(path))
    expected = dict(source_sha=SOURCE_SHA, native=BOX, control=CONTROL_K, box_library=NATIVE_LIB)
    for key, digest in expected.items():
        if source_field(images, key) != digest:
            raise ValueError(f"frozen images.json {key} differs")
    if source_sha.upper() != SOURCE_SHA or images["state_format"] != "KPSTATE1" or not images["compiler"]:
        raise ValueError("wrong source archive, compiler or wire format")
    for key in ("ours", "box", "library", "adapter", "wire_check", *expected):
        images[key] = source_field(images, key)
    adapter = root/"adapter"/"sources.json"
    if sha(adapter.read_bytes()) != images["adapter"]:
        raise ValueError("diagnostic adapter receipt differs")
    sources = json.loads(read_text(adapter))
    for name, digest in SOURCES.items():
        if source_field(sources[name], "source") != digest:
            raise ValueError(f"wrong a378c2e comparator source: {name}")
        adapted = adapter.parent/name
        diagnostic = source_field(sources[name], "diagnostic")
        if sha(adapted.read_bytes()) != diagnostic:
            raise ValueError(f"adapted comparator differs from its receipt: {name}")
    for name in HEADERS:
        witness = adapter.parent/name
        if sha(witness.read_bytes()) != source_field(images["headers"], name):
            raise ValueError(f"archived diagnostic header differs from the build receipt: {name}")
    wire = json.loads(read_text(root/"wire-check.json"))
    check_samples(wire["loads"])
    example = (root/"wire-example.kpstate").read_bytes()
    if wire["exit"] != 0 or source_field(wire, "sha") != images["wire_check"] or sha(example) != source_field(wire, "example_sha"):
        raise ValueError("wire-format check receipt differs")
    if example != struct.pack("<8sIII13f", b"KPSTATE1", 1, 1, 0, -0., 0., 0., -1., *([0.]*9)):
        raise ValueError("signed zero or body layout differs in the wire witness")
    images["manifest_sha"] = sha(path.read_bytes())
    return images


def run_meta(stem, scene, source, program, circle, pos, images):
    meta = json.loads(read_text(stem.with_suffix(".json")))
    expected = dict(round=circle, scene=scene, source=source, program=program, mask=8192, threads=1, frames=FRAMES,
                    position=pos, arguments=ARGS[program], exit=0)
    launch(meta, expected, stem)
    if source_field(meta, "exe_sha") != images[program]:
        raise ValueError(f"executable differs from build receipt: {stem}")
    for key in ("scene_sha", "pose_sha", "exe_sha"):
        meta[key] = source_field(meta, key)
    bodies = verified(stem, "bodies", meta["sha256"]).strip()
    if meta["bodies_moving"] != BODY_COUNT-1 or bodies != str(meta["bodies_moving"]):
        raise ValueError(f"moving body count differs: {stem}")
    return meta


def capture(root, scene, source, images, reference_run, states):
    stem = root/f"capture-{scene}-{source}"
    meta = run_meta(stem, scene, source, source, 0, 0, images)
    control, expected_trace = reference_run
    if meta["scene_sha"] != control["scene_sha"]:
        raise ValueError(f"capture does not use the reference scene: {stem}")
    evidence = meta["sha256"]
    digest = trace(verified(stem, "log", evidence))
    if digest != expected_trace:
        raise ValueError(f"capture changed the natural TRACE: {stem}")
    clocks = rows(verified(stem, "clock", evidence), CLOCK)
    if any(r["step_ms"] <= 0 for r in clocks):
        raise ValueError(f"invalid natural step timer: {stem}")
    states.read(root/f"{scene}-{source}.kpstate", meta["pose_sha"])
    meta["trace_sha"] = digest
    meta["capture_receipt_sha"] = sha(stem.with_suffix(".json").read_bytes())
    return meta


def group_times(x, ours):
    search = x["pairs"] if ours else x["pairs"] + x["collide"]
    prepare = x["prepare"] if ours else x["setup"] + x["prepare"]
    publish = x["store"] if ours else x["bounce"] + x["store"] + x["transforms"] + x["tree"]
    return dict(search=search, prepare=prepare, warm=x["warm"], push=x["push"], relax=x["relax"],
                velocities=x["velocities"], motion=x["motion"], publish=publish)


def group_counts(x, bodies, ours):
    patches = x["patches" if ours else "manifolds"]
    row_steps, body_steps = x["rows"]*SUBSTEPS, bodies*SUBSTEPS
    return dict(search=1, prepare=patches, warm=row_steps, push=row_steps, relax=row_steps,
                velocities=body_steps, motion=body_steps, publish=1)


@dataclass
class Run:
    meta: dict
    clock: list
    ms: dict
    count: dict
    counters: dict
    wall: float
    residual: float
    restore: float
    over: int
    max_excess: float
    count_digest: str


def aggregate(meta, clock, stages, counters):
    ours = meta["program"] == "ours"
    times, counts = {k: [] for k in GROUPS}, {k: 0 for k in GROUPS}
    differences = []
    for c, s, p in zip(clock, stages, counters, strict=True):
        if c["step_ms"] <= 0:
            raise ValueError("nonpositive external step time")
        t = group_times(s, ours)
        n = group_counts(p, meta["bodies_moving"], ours)
        for k in GROUPS:
            times[k].append(t[k])
            counts[k] += n[k]
        differences.append(math.fsum(t.values()) - c["step_ms"])
    ms = {key: math.fsum(series) for key, series in times.items()}
    names = COUNT_NAMES[meta["program"]]
    totals = {name: sum(row[name] for row in counters) for name in names}
    fingerprint = sha(json.dumps([[row[k] for k in names] for row in counters], separators=(",", ":")).encode())
    # Порядок округления: 8 стадий K с 9 знаками либо 13 стадий Box3D с 6, плюс внешний таймер с 9 знаками.
    epsilon = (8 * 0.5e-9 if ours else 13 * 0.5e-6) + 0.5e-9
    wall = math.fsum(row["step_ms"] for row in clock)
    return Run(meta, clock, ms, counts, totals, wall, wall-math.fsum(ms.values()),
               math.fsum(row["restore_ms"] for row in clock), sum(d > epsilon for d in differences),
               max(0.0, max(differences)), fingerprint)


def read_run(root, circle, scene, source, program, pos, images, captured, states):
    stem = root / f"{circle}-{scene}-{source}-{program}"
    meta = run_meta(stem, scene, source, program, circle, pos, images)
    if any(meta[k] != captured[k] for k in ("scene_sha", "pose_sha", "bodies_moving")):
        raise ValueError(f"replay does not match the verified capture: {stem}")
    clock = rows(verified(stem, "clock", meta["sha256"]), CLOCK)
    for col, tol in ERRORS.items():
        if any(row[col] > tol for row in clock):
            f = next(r for r in clock if r[col] > tol)
            raise ValueError(f"{stem} frame {f['frame']}: {col}={f[col]} > {tol}")
    meta["trace_sha"] = trace(verified(stem, "log", meta["sha256"]))
    meta["readback_sha"] = states.read(stem.with_suffix(".readback"), source_field(meta["sha256"], "readback"))
    ours = program == "ours"
    stages = stage_times(verified(stem, "stages", meta["sha256"]), "flush" if ours else "box")
    counters = rows(verified(stem, "packing", meta["sha256"]), PACK, counts=True) if ours else stages
    for x in counters:
        bad = (x["wide_patches"] + x["scalar_patches"] != x["patches"] or x["recycled"] > x["patches"]) if ours else x["sat_hits"] > x["sat"]
        if bad:
            raise ValueError(f"inconsistent counters in {stem}")
    if ours and any((s["manifolds"], s["rows"]) != (p["patches"], p["rows"]) for s, p in zip(stages, counters)):
        raise ValueError(f"Kinetica stage and packet counters disagree: {stem}")
    return aggregate(meta, clock, stages, counters)


def controlled(root, control, images, states):
    series, captured, last = {}, {}, None
    for scene in SCENES:
        for source in ENGINES:
            key = (scene, source)
            info = capture(root, scene, source, images, control[key], states)
            if last is not None and stamp(info["start_utc"]) < last:
                raise ValueError(f"natural captures overlap or use the wrong order: {key}")
            last = stamp(info["end_utc"])
            series[key], captured[key] = [], info
    for r in ROUNDS:
        for i in range(2):
            for j in range(2):
                s, w = (i+r-1)%2, (j+r-1)%2
                scene, source = key = SCENES[s], ENGINES[w]
                pair = {}
                for pos in range(2):
                    p = ENGINES[(s+w+r-1+pos)%2]
                    run = read_run(root, r, scene, source, p, pos, images, captured[key], states)
                    if stamp(run.meta["start_utc"]) < last:
                        raise ValueError(f"replays overlap or use the wrong order: {r}/{scene}/{source}/{p}")
                    last = stamp(run.meta["end_utc"])
                    pair[p] = run
                series[key].append([pair[p] for p in ENGINES])
    return series, captured


def attribution(k, b, group):
    nk, nb = k.count[group], b.count[group]
    tk, tb = k.ms[group], b.ms[group]
    ck, cb = (1e6*tk/nk if nk else None), (1e6*tb/nb if nb else None)
    delta = (tk-tb)/FRAMES
    if nk and nb:
        work = (nk-nb)*cb / (1e6*FRAMES)
        cost = nk*(ck-cb) / (1e6*FRAMES)
        if abs(delta-work-cost) > 1e-9*max(1, abs(delta)):
            raise ValueError(f"nonclosing attribution at {group}")
    else:
        work, cost = None, None
    return nk/FRAMES, nb/FRAMES, ck, cb, tk/FRAMES, tb/FRAMES, delta, work, cost


def group_table(sequence):
    lines = header("Группа", "n K / кадр", "n B / кадр", "c K, нс", "c B, нс", "K, мс", "B, мс",
                   "Δ, мс", "Δ числа, мс", "Δ цены, мс")
    ranking = []
    for group, (label, unit) in GROUPS.items():
        columns = list(zip(*(attribution(k, b, group) for k, b in sequence)))
        lines.append(cells([f"{label} ({unit})", *(show(col) for col in columns)]))
        ranking.append((mean(columns[6]), label))
    ranking.sort(reverse=True)
    lines += ["", "Три наибольших подписанных разности времени групп за кадр, мс. " +
              ", ".join(f"{label} {ms:+.4f}" for ms, label in ranking[:3]) + "."]
    return lines


def reconciliation(sequence):
    lines = header("Программа", "Внешний шаг, мс", "Сумма групп, мс", "Остаток, мс", "Покрытие групп, %",
                   "Восстановление отдельно, мс", "Кадров с превышением", "Наибольшее превышение, мс")
    for engine, runs in zip(ENGINES, zip(*sequence)):
        times = [[getattr(r, n)/FRAMES for r in runs] for n in ("wall", "residual", "restore")]
        measured = [math.fsum(r.ms.values()) for r in runs]
        shares = [100*v/r.wall for v, r in zip(measured, runs)]
        lines.append(cells([engine, show(times[0]), show([v/FRAMES for v in measured]), show(times[1]),
                            show(shares), show(times[2]), sum(r.over for r in runs),
                            f"{max(r.max_excess for r in runs):.6f}"]))
    delta = [(k.wall-b.wall)/FRAMES for k, b in sequence]
    residual = [(k.residual-b.residual)/FRAMES for k, b in sequence]
    groups = [math.fsum((k.ms[g]-b.ms[g]) for g in GROUPS)/FRAMES for k, b in sequence]
    if any(abs(d-r-g)>1e-9 for d, r, g in zip(delta, residual, groups)):
        raise ValueError("external wall delta did not close with signed remainder")
    lines += ["", f"Δ внешнего шага {show(delta)} мс, сумма Δ групп {show(groups)} мс, "
              f"разность остатков {show(residual)} мс. Интервалы посчитаны для каждой величины внутри круга."]
    for engine, runs in zip(ENGINES, zip(*sequence)):
        shares = [100*(1 - r.residual/r.wall) for r in runs]
        passed = min(shares) >= 90 and all(r.over == 0 for r in runs)
        lines += ["", f"Группы {engine} покрыли {min(shares):.3f}–{max(shares):.3f} % внешнего шага по пяти кругам. "
                  f"Критерий ≥90 % в каждом круге без необъяснённого превышения времени кадра — {'да' if passed else 'нет'}."]
    return lines


def input_table(sequence):
    lines = header("Ошибка", "Предел", "Максимум K", "Максимум B", "Расхождение K–B, нижняя граница",
                   "Расхождение K–B, верхняя граница")
    for name, limit in ERRORS.items():
        pairs = [(x[name], y[name]) for k, b in sequence for x, y in zip(k.clock, b.clock, strict=True)]
        vals = [limit, max(x for x, _ in pairs), max(y for _, y in pairs),
                max(abs(x-y) for x, y in pairs), max(x+y for x, y in pairs)]
        lines.append(cells([name, *(f"{v:.9g}" for v in vals)]))
    return lines


def bit_evidence(sequence, states):
    digests = {}
    for r, (k, b) in enumerate(sequence, 1):
        target = k.meta["pose_sha"]
        paths = (("Вход → K", target, k.meta["readback_sha"]), ("Вход → B", target, b.meta["readback_sha"]),
                 ("K → B", k.meta["readback_sha"], b.meta["readback_sha"]))
        for key in paths:
            digests.setdefault(key, []).append(r)
    lines = header("Сравнение", "Круги", "SHA-256 слева / справа", "Разных float32 / байт / бит",
                   "Из них пар ±0", "Кватернионов с инверсией 4 знаков",
                   "max Δ положения, м / q / скорости, м/с / вращения, рад/с")
    details = []
    for (label, a, b), rounds in digests.items():
        changed, zeros, nbytes, nbits, inverted, maximum = states.compare(a, b)
        lines.append(cells([label, ", ".join(map(str, rounds)), f"`{a}` / `{b}`",
                            f"{sum(changed)} / {nbytes} / {nbits}", sum(zeros), inverted,
                            " / ".join(f"{v:.9g}" for v in maximum)]))
        for r in rounds:
            for name, n, z in zip(WIRE_FIELDS, changed, zeros, strict=True):
                details.append([r, label, a, b, name, FRAMES*BODY_COUNT, n, z])
    return lines, details


def provenance(sequence):
    k, b = sequence[0]
    lines = [f"SHA-256 сцены `{k.meta['scene_sha']}`, KPSTATE1 `{k.meta['pose_sha']}`, "
             f"K `{k.meta['exe_sha']}`, Box3D `{b.meta['exe_sha']}`. Подвижных тел {k.meta['bodies_moving']}.", "",
             *header("Круг", "Позиции K/B", "K, ядра 12/13", "B, ядра 12/13", "n кадров K/B")]
    for i, (k, b) in enumerate(sequence, 1):
        load = [" → ".join(f"{r.meta['loads'][t]['12']}/{r.meta['loads'][t]['13']}" for t in ("first", "second"))
                for r in (k, b)]
        lines.append(cells([i, f"{k.meta['position']}/{b.meta['position']}", *load, f"{len(k.clock)}/{len(b.clock)}"]))
    lines += ["", *header("Движок", "Исходный счётчик", "Исполнений за кадр")]
    for engine, runs in zip(ENGINES, zip(*sequence)):
        for name in COUNT_NAMES[engine]:
            lines.append(cells([engine, name, show([r.counters[name]/FRAMES for r in runs])]))
        if engine == "box":
            values = [(r.counters["awake"] - r.counters["recycled"])/FRAMES for r in runs]
            lines.append(cells([engine, "awake − recycled (диагностическая разность)", show(values)]))
        else:
            values = [(r.counters["patches"] - r.counters["recycled"])/FRAMES for r in runs]
            lines.append(cells([engine, "свежие положительные площадки", show(values)]))
    for engine, runs in zip(ENGINES, zip(*sequence)):
        count_set, trace_set = {r.count_digest for r in runs}, {r.meta["trace_sha"] for r in runs}
        lines += ["", f"{engine}: различных последовательностей счётчиков {len(count_set)}/5, следов после шага {len(trace_set)}/5."]
    return lines


METHOD = (
    "Пять кругов по 600 кадров, два источника состояния KPSTATE1. В каждой паре оба исполнителя прочитали один файл. "
    "Числа с интервалами — среднее и 95 % интервал Стьюдента пяти парных результатов, t = 2,776. "
    "Сон выключен, 32 подшага. Стадии суммируются по тем же кадрам, что внешний таймер шага.",
    "Сначала в каждом круге складываются n и время группы по 600 кадрам. c = Σt/Σn в нс. "
    "Вклад числа операций равен (nK − nB)·cB, вклад цены равен nK·(cK − cB). При нулевом счётчике "
    "цена отсутствующей операции и разложение не определены, полная разность измеренных времён остаётся в Δ. "
    "Общее покрытие вычислено из суммы непересекающихся групп и внешнего времени, остаток сохраняет знак.",
    "Нормали идут по точкам. Тёплый старт загружает импульсы точки и всей площадки. "
    "Коррекция выполняет нормальную часть. Релаксация включает нормаль, трение и кручение, при заданном сопротивлении также качение. "
    "Знаменатель «строка × подшаг» выражает число логических посещений. Стоимость включает общую работу площадки, заполнение SIMD и диспетчеризацию. "
    "Число ненулевых импульсов и эксклюзивная цена одной инструкции требуют отдельных счётчиков.",
    "В K поиск включает перенос и свежую геометрию, подготовка включает свойства тел и раскраску. "
    "В Box3D setup и prepare учтены в подготовке, часть работы графа выполняется при collide. "
    "Полные step и solve у Box3D — родительские интервалы. Transforms и refit следуют за решением ограничений внутри solve. "
    "SplitIslands может пересекаться с другими фазами. Его время не добавлено. Завершение K включает отскок, запись и finishMotion, "
    "у B это bounce, store, transforms и refit. Счётчик awake − recycled относится к проходу контактов и требует отдельной сверки свежих запросов.",
    "Для группы поиска и завершения n = один кадр. Разность числа единиц этого масштаба равна нулю по определению. "
    "Это не даёт доли кандидатов, GJK или переноса. Для каждой неразделённой операции строгие границы вклада — от нуля до времени её группы. "
    "Порог 90 % для покрытия групп и порог для отдельных операций — разные проверки.",
    "Ошибка вращения — меньшая евклидова хорда для q и −q. Для каждой величины и кадра прибор даёт максимум по телам относительно заданного состояния. "
    "Из неравенства треугольника получаются границы расхождения применённых состояний |eK − eB| и eK + eB. В таблице дан максимум каждой границы по всем кадрам и кругам.",
    "Двоичное сравнение восстанавливает данные о 65 телах, в том числе о полу. Время операций на телах нормируется на "
    "64 подвижных тела. Различия IEEE включают знак нуля и смену знака кватерниона. Физическая ошибка ориентации учитывает "
    "эквивалентность q и −q. Расстояния между прочитанными binary32 из файлов и внутренние ошибки постановки в .clock показаны раздельно."
)


def replay(root, out, control, source_sha):
    refs, s1 = reference(control)
    images, states = image_receipt(root, source_sha), States()
    data, captures = controlled(root, refs, images, states)
    lines = ["S1 исходной a378c2e не пройдена. Для двух куч проверены четыре естественных захвата и 40 повторов.",
             "", "# Время операций при восстановлении общего входного состояния", "",
             f"SHA-256 images.json `{images['manifest_sha']}`, архива исходников `{images['source_sha']}`, "
             f"сборки переходников `{images['adapter']}`, библиотеки K `{images['library']}`, "
             f"библиотеки Box3D `{images['box_library']}`. Компилятор {images['compiler']}.", ""]
    lines += [text for para in METHOD for text in (para, "")]
    all_bits = []
    for (scene, source), sequence in data.items():
        info = captures[scene, source]
        loads = info["loads"]
        bits, details = bit_evidence(sequence, states)
        all_bits.extend([scene, source, *row] for row in details)
        lines += [f"## {scene}, состояния {source}", "", *group_table(sequence), "", *reconciliation(sequence),
                  "", *input_table(sequence), "", *bits, "", f"Естественный захват: ядра 12/13 "
                  f"{loads['first']['12']}/{loads['first']['13']} → {loads['second']['12']}/{loads['second']['13']}. "
                  f"SHA-256 квитанции `{info['capture_receipt_sha']}`. Все 600 строк естественного следа совпадают "
                  f"с исходным подписанным журналом time/1. SHA-256 TRACE (UTF-8, LF в том числе последняя) `{info['trace_sha']}`.",
                  "", *provenance(sequence), ""]
    out.write_text("\n".join(lines+s1)+"\n", encoding="utf-8")
    with out.with_name(out.stem+"-bits.csv").open("w", encoding="utf-8", newline="") as stream:
        writer = csv.writer(stream, lineterminator="\n")
        writer.writerow(["scene", "source", "round", "comparison", "left_sha256", "right_sha256",
                         "field", "values", "different_float32", "opposite_zero"])
        writer.writerows(all_bits)
    with out.with_suffix(".csv").open("w", encoding="utf-8", newline="") as stream:
        writer = csv.writer(stream, lineterminator="\n")
        writer.writerow(["scene", "source", "round", "group", "unit", "frames", "n_ours", "n_box", "ours_ms", "box_ms",
                         "ours_ns_per_unit", "box_ns_per_unit", "delta_ms_per_frame", "delta_work_ms_per_frame",
                         "delta_cost_ms_per_frame", "ours_step_ms", "box_step_ms", "ours_restore_ms", "box_restore_ms"])
        for (scene, source), sequence in data.items():
            for r, (k, b) in enumerate(sequence, 1):
                for g, (_, unit) in GROUPS.items():
                    values = attribution(k, b, g)
                    writer.writerow([scene, source, r, g, unit, FRAMES, k.count[g], b.count[g], k.ms[g], b.ms[g],
                                     *values[2:4], *values[6:], k.wall, b.wall, k.restore, b.restore])


NATIVE_LOG = {"pairs": "поиск пар", "collide": "точки контакта", "setup": "подготовка решателя",
              "prepare": "подготовка пар", "velocities": "скорости", "warm": "тёплый старт", "push": "толкание",
              "motion": "позиции", "relax": "расслабление", "bounce": "отскок", "store": "запись импульсов",
              "transforms": "позы тел", "tree": "дерево", "step": "кадр"}


def historical(archive, scene, program):
    stem = f"stages/1-{scene}-{program}"
    get = lambda ext: archive.extractfile(stem+"."+ext).read()
    meta = json.loads(get("json"))
    # В полном списке heap-64 стоит на позиции 4, heapb-64 — на 6. На обеих K запускается первой.
    expected_pos = 0 if program == "ours" else 1
    launch(meta, dict(scene=scene, program=program, position=expected_pos, phase="stages", mask=8192, threads=1,
                      frames=FRAMES, protocol=9, round=1, exit=0, arguments=ARGS[program],
                      exe_sha=CONTROL_K if program=="ours" else BOX), stem)
    if program == "ours" and PureWindowsPath(meta["exe"]).parent.parent.name != "a378c2e":
        raise ValueError("historical Kinetica revision changed")
    raw = get("log")
    if sha(raw) != get("ok").decode().strip():
        raise ValueError(f"digest: {stem}.log")
    log = raw.decode("utf-8-sig")
    traces = [json.loads(line)["frame"] for line in log.splitlines() if line.startswith('{"frame":')]
    if traces != list(range(FRAMES)):
        raise ValueError(f"incomplete trace: {stem}")
    outer = re.findall(r"^кадр, мс: .* среднее ([\d.]+)\r?$", log, re.M)
    if len(outer) != 1:
        raise ValueError(f"outer clock {stem}")
    if program == "ours":
        frames = stage_times(get("stages").decode("utf-8-sig"), "flush")
        values = [group_times(x, True) for x in frames]
        return {g: mean(v[g] for v in values) for g in GROUPS}, float(outer[0]), None, meta
    rows = re.findall(r"^стадия Box3D\s+(.+?)\s+([\d.]+) мс на кадр", log, re.M)
    names = {k.strip(): float(v) for k, v in rows}
    stages = {en: names[ru] for en, ru in NATIVE_LOG.items()}
    return group_times(stages, False), float(outer[0]), stages["step"], meta


def native_witness(control, archive_path, scene):
    stem = f"./{scene}-box"
    official = f"stages/1-{scene}-box"
    with tarfile.open(archive_path) as archive:
        data = json.loads(archive.extractfile(stem+".json").read())
        native = json.loads(control.extractfile(official+".json").read())
        if (data["scene_sha"], data["arguments"], data["affinity"]) != (native["scene_sha"], ["32", "240", "480"], 8192):
            raise ValueError(f"diagnostic native configuration: {scene}")
        check_samples(data["loads"])
        text = {}
        for ext in ("log", "stages", "csv"):
            raw = archive.extractfile(stem+"."+ext).read()
            if sha(raw) != data[ext+"_sha"].upper():
                raise ValueError(f"diagnostic native checksum: {scene}.{ext}")
            text[ext] = raw.decode("utf-8-sig")
    raw = control.extractfile(official+".log").read().decode("utf-8-sig")
    physical = lambda x: [line for line in x.splitlines() if line.startswith('{"frame":')]
    if len(physical(raw)) != FRAMES or physical(raw) != physical(text["log"]):
        raise ValueError(f"different diagnostic native trajectory: {scene}")
    external = step_times(text["csv"], "box")
    stages = stage_times(text["stages"], "box")
    covered = [math.fsum(group_times(s, False).values()) for s in stages]
    over = sum(c > w + .000007 for c, w in zip(covered, external))
    return [scene, data["sha"], f"{mean(external):.6f}", f"{mean(covered):.6f}",
            f"{mean(external)-mean(covered):.6f}", f"{100*mean(covered)/mean(external):.4f}",
            f"{min(100*c/w for c, w in zip(covered, external)):.4f}", over]


def natural(path, out, diagnostic, control):
    lines = ["На естественных траекториях a378c2e покрытие чистого шага Kinetica по этому архиву не проверено. "
             "Штатная программа Box3D напечатала средние стадий. Общие входные состояния двух движков здесь не восстанавливались.",
             "", f"Диагностический круг 16 сцен, ниже две назначенные кучи, 600 кадров на каждую программу. "
             f"SHA-256 архива `{sha(path.read_bytes())}`. Для S1 используются отдельные [пять кругов всех сцен](ratios.md).",
             "", "В Kinetica внешний таймер начинает отсчёт перед callback шага и останавливается после его возврата. "
             "Внутри callback за world.step вызывается StageLog::finish со вторым полным поиском PairFinder. "
             "Файл .stages содержит интервалы от начала наблюдения до уведомления Memory. "
             "Внешнее время включает стоимость прибора. Частное от деления суммы стадий на этот таймер не является покрытием чистого world.step.",
             "", "У Box3D b3Profile.step покрывает непосредственно внутренний шаг. Pairs и collide отделены от solve. "
             "Из solve взяты непересекающиеся дочерние стадии, включая transforms и refit. "
             "SplitIslands может пересекаться с другими фазами. Для границ покрытия учтено округление 13 средних до 0,001 мс "
             "и округление родительского таймера. Цена единичной операции и интервалы Стьюдента требуют отдельного опыта.", ""]
    with tarfile.open(path) as t:
        if t.extractfile("stages/done.txt").read().strip() != b"DONE":
            raise ValueError("incomplete historical archive")
        for scene in SCENES:
            k, k_outer, _, km = historical(t, scene, "ours")
            b, b_outer, internal, bm = historical(t, scene, "box")
            if km["scene_sha"] != bm["scene_sha"]:
                raise ValueError(f"scene changed {scene}")
            total = math.fsum(b.values())
            lower = 100*(total-13*.0005)/(internal+.0005)
            upper = min(100, 100*(total+13*.0005)/(internal-.0005))
            lines += [f"## {scene}", "", *header("Группа", "K, мс/кадр", "Box3D, мс/кадр", "K − B, мс/кадр")]
            lines += [cells([GROUPS[g][0], f"{k[g]:.4f}", f"{b[g]:.3f}", f"{k[g]-b[g]:+.4f}"]) for g in GROUPS]
            lines += ["", f"Сумма групп K {math.fsum(k.values()):.5f} мс, внешний callback с диагностикой {k_outer:.3f} мс. "
                      f"Сумма групп Box3D {total:.3f} мс, внутренний b3Profile.step {internal:.3f} мс, "
                      f"покрытие внутреннего интервала {lower:.2f}–{upper:.2f} %. Внешний callback Box3D {b_outer:.3f} мс.",
                      "", f"SHA-256 K `{km['exe_sha']}`, Box3D `{bm['exe_sha']}`, сцены `{km['scene_sha']}`.", ""]
        if diagnostic:
            lines += ["## Покадровый контроль Box3D с диагностическим исполняемым файлом", "",
                      "Все 600 строк движения Box3D в каждой куче совпадают с официальной программой. "
                      "Внешний таймер включает вызов b3World_Step, чтение и сложение b3Profile. Вывод профиля и обход "
                      "касающихся тел происходят после остановки таймера. Цены этого сеанса приведены отдельно. "
                      f"SHA-256 архива `{sha(diagnostic.read_bytes())}`.", "",
                      *header("Сцена", "SHA-256 диагностического Box3D", "Внешний таймер, мс", "Группы, мс",
                              "Остаток, мс", "Покрытие 600 кадров, %", "Минимум по кадру, %", "Превышений wall")]
            lines += [cells(native_witness(t, diagnostic, s)) for s in SCENES] + [""]
    lines += ["Источник границ таймеров в a378c2e — validation/engines/ours.cpp:125 и :233, validation/engines/common.h:953. "
              "В закреплённом Box3D — physics_world.c:1101, :1140, :1148 и solver.c:1247–1370, :1890, :1996, :2176."]
    refs, s1 = reference(control)
    lines += ["", "SHA-256 неизменяемых естественных следов для будущих захватов. Каноническая форма — "
              "600 исходных строк TRACE, UTF-8, LF после каждой строки.", "", *header("Сцена", "Движок", "SHA-256 TRACE")]
    for (scene, program), (_, digest) in refs.items():
        lines.append(cells([scene, program, f"`{digest}`"]))
    out.write_text("\n".join(lines+["", *s1])+"\n", encoding="utf-8")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=("replay", "natural"))
    parser.add_argument("source", type=Path, help="каталог artifacts или исходный a378c2e/stages.tar.gz")
    parser.add_argument("out", type=Path, help="файл отчёта .md")
    parser.add_argument("--native-replay", type=Path, help="для natural: отдельный архив с таймером Box3D вокруг шага")
    parser.add_argument("--control", type=Path, help="первоначальный архив runs.tar.gz a378c2e или его каталог time")
    parser.add_argument("--source-sha", help="закреплённый SHA-256 полного архива исходной физики, переданный сборщику")
    args = parser.parse_args()
    if args.mode == "natural":
        natural(args.source, args.out, args.native_replay, args.control or args.source.with_name("runs.tar.gz"))
    elif args.native_replay:
        parser.error("--native-replay относится к режиму natural")
    elif not args.control or not args.source_sha:
        parser.error("replay requires --control and --source-sha")
    else:
        replay(args.source, args.out, args.control, args.source_sha)
