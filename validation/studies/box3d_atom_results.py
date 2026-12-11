"""Два источника входных состояний, две кучи, пять парных кругов. Время во входных файлах в мс."""
import argparse
import csv
import hashlib
import io
import json
import math
import re
import tarfile
from dataclasses import dataclass
from pathlib import Path, PureWindowsPath
from statistics import mean, stdev

from box3d_replay_peaks import stage_times, step_times
from box3d_results import BOX, check_samples, read_text

SCENES = ("heap-64", "heapb-64")
ENGINES = ("ours", "box")
ROUNDS = range(1, 6)
FRAMES = 600
SUBSTEPS = 32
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
    value = meta[key].upper()
    if not re.fullmatch(r"[0-9A-F]{64}", value):
        raise ValueError(f"invalid SHA-256 field {key}")
    return value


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
    # K stages have 4 decimals, B has 6. A reported sum can exceed the external clock by rounding alone.
    epsilon = (8 * 0.00005 if ours else 13 * 0.0000005) + 0.0000005
    wall = math.fsum(row["step_ms"] for row in clock)
    return Run(meta, clock, ms, counts, totals, wall, wall-math.fsum(ms.values()),
               math.fsum(row["restore_ms"] for row in clock), sum(d > epsilon for d in differences),
               max(0.0, max(differences)), fingerprint)


def read_run(root, circle, scene, source, program):
    stem = root / f"{circle}-{scene}-{source}-{program}"
    meta = json.loads(read_text(stem.with_suffix(".json")))
    expected = dict(round=circle, scene=scene, source=source, program=program, mask=8192, threads=1, frames=FRAMES)
    if any(meta.get(k) != v for k, v in expected.items()) or not isinstance(meta["bodies_moving"], int) or meta["bodies_moving"] <= 0:
        raise ValueError(f"metadata: {stem}")
    for k in ("scene_sha", "pose_sha", "exe_sha"):
        meta[k] = source_field(meta, k)
    check_samples(meta["loads"])
    clock = rows(verified(stem, "clock", meta["sha256"]), CLOCK)
    for col, tol in ERRORS.items():
        if any(row[col] > tol for row in clock):
            f = next(r for r in clock if r[col] > tol)
            raise ValueError(f"{stem} frame {f['frame']}: {col}={f[col]} > {tol}")
    verified(stem, "log", meta["sha256"])
    ours = program == "ours"
    stages = stage_times(verified(stem, "stages", meta["sha256"]), "flush" if ours else "box")
    counters = rows(verified(stem, "packing", meta["sha256"]), PACK, counts=True) if ours else stages
    for x in counters:
        bad = (x["wide_patches"] + x["scalar_patches"] != x["patches"] or x["recycled"] > x["patches"]) if ours else x["sat_hits"] > x["sat"]
        if bad:
            raise ValueError(f"inconsistent counters in {stem}")
    return aggregate(meta, clock, stages, counters)


def controlled(root):
    series, scenes, states, images, bodies = {}, {}, {}, {}, {}
    for scene in SCENES:
        for source in ENGINES:
            sequence, seen_order, signatures = [], None, {}
            for r in ROUNDS:
                pair = [read_run(root, r, scene, source, p) for p in ENGINES]
                positions = [v.meta["position"] for v in pair]
                order = positions[0] < positions[1]
                if sorted(positions) != [0, 1] or order == seen_order:
                    raise ValueError(f"order {scene}/{source}, round {r}: {positions}")
                seen_order = order
                for i, v in enumerate(pair):
                    m = v.meta
                    for registry, key, val in ((states, (scene, source), m["pose_sha"]), (scenes, scene, m["scene_sha"]),
                                               (images, m["program"], m["exe_sha"]), (bodies, scene, m["bodies_moving"]),
                                               (signatures, i, v.count_digest)):
                        if registry.setdefault(key, val) != val:
                            raise ValueError(f"changed input, executable, body or operation count: {scene}/{source}/{r}/{i}")
                sequence.append(pair)
            series[scene, source] = sequence
    return series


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
    "Область отчёта — две кучи. Приёмка S1 требует отдельной таблицы по всему набору 16 сцен."
)


def replay(root, out):
    data = controlled(root)
    lines = ["# Время операций на одинаковых входных состояниях", ""]
    lines += [text for para in METHOD for text in (para, "")]
    for (scene, source), sequence in data.items():
        lines += [f"## {scene}, состояния {source}", "", *group_table(sequence), "", *reconciliation(sequence),
                  "", *input_table(sequence), "", *provenance(sequence), ""]
    out.write_text("\n".join(lines), encoding="utf-8")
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
    vals = (meta["scene"], meta["program"], meta["position"], meta["phase"], meta["mask"], meta["threads"], meta["frames"])
    if vals != (scene, program, expected_pos, "stages", 8192, 1, FRAMES) or meta.get("exit") != 0:
        raise ValueError(f"metadata: {stem}")
    if program == "box" and meta["exe_sha"] != BOX:
        raise ValueError("native image changed")
    if program == "ours" and PureWindowsPath(meta["exe"]).parent.parent.name != "a378c2e":
        raise ValueError("historical Kinetica revision changed")
    check_samples(meta["loads"])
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


def natural(path, out, diagnostic):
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
    out.write_text("\n".join(lines)+"\n", encoding="utf-8")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=("replay", "natural"))
    parser.add_argument("source", type=Path, help="каталог artifacts или исходный a378c2e/stages.tar.gz")
    parser.add_argument("out", type=Path, help="файл отчёта .md")
    parser.add_argument("--native-replay", type=Path, help="для natural: отдельный архив с таймером Box3D вокруг шага")
    args = parser.parse_args()
    if args.mode == "natural":
        natural(args.source, args.out, args.native_replay)
    elif args.native_replay:
        parser.error("--native-replay относится к режиму natural")
    else:
        replay(args.source, args.out)
