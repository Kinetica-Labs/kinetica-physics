"""Разложение Linux KPSTATE1 по непересекающимся стадиям, по пяти парам на каждом из четырёх входов."""
import argparse
import csv
import hashlib
import json
import math
from datetime import datetime
from pathlib import Path
from statistics import mean

from box3d_atom_results import (BODY_COUNT, CLOCK, ENGINES, ERRORS, FRAMES, GROUPS, PACK, ROUNDS,
                                SCENES, States, aggregate, attribution, bounds, group_times, rows, trace)
from box3d_replay_peaks import stage_times
from box3d_results import TIME
from box3d_linux_run import COMMANDS


# Единица числа n для цены c. Калибровка по геометрическим строкам включает холостые SIMD-полосы.
UNIT = {"search": "кадр", "prepare": "положительная площадка", "warm": "геометрическая строка × подшаг",
        "push": "геометрическая строка × подшаг", "relax": "геометрическая строка × подшаг",
        "velocities": "движущееся тело × подшаг", "motion": "движущееся тело × подшаг", "publish": "кадр"}
METRICS = ("n_k", "n_b", "c_k_ns", "c_b_ns", "k_ms", "b_ms", "delta_ms", "number_ms", "cost_ms")
DENOMINATED = ("prepare", "warm", "push", "relax", "velocities", "motion")


def digest(path):
    value = hashlib.sha256()
    with path.open("rb") as f:
        for block in iter(lambda: f.read(256 * 1024), b""):
            value.update(block)
    return value.hexdigest().upper()


def packing(path):
    with path.open(newline="") as f:
        table = csv.DictReader(f)
        if tuple((table.fieldnames or ())[:len(PACK)]) != PACK:
            raise ValueError(f"{path}: unknown counter layout {table.fieldnames}")
        result = []
        for frame, row in enumerate(table):
            values = {k: int(row[k]) for k in PACK}
            if values["frame"] != frame or min(values.values()) < 0:
                raise ValueError(f"{path}: invalid counters at frame {frame}")
            if values["wide_patches"] + values["scalar_patches"] != values["patches"]:
                raise ValueError(f"{path}: incompatible W8 and scalar counts at {frame}")
            if values["recycled"] > values["patches"]:
                raise ValueError(f"{path}: recycled positive patches exceed all positive patches at {frame}")
            result.append(values)
    if len(result) != FRAMES:
        raise ValueError(f"{path}: expected {FRAMES} rows")
    return result


def spelling(values):
    stats = bounds(values)
    if stats is None:
        return "—"
    average, low, high = stats
    return f"{average:.4g} [{low:.4g}, {high:.4g}]"


def write_csv(path, fields, data):
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream, lineterminator="\n")
        writer.writerow(fields)
        writer.writerows(data)


def receipt(stem, scene, engine, images, target=None):
    record = json.loads(stem.with_suffix(".json").read_text())
    info = record["identity"]
    args = info["args"]
    if args[:3] != ["taskset", "-c", "1"] or args[4:] != COMMANDS[engine] or info["exe_sha256"] != images[engine]:
        raise ValueError(f"{stem}: executable, arguments or affinity")
    env = info["env"]
    if (env["TRACE"], env["FRAMES"], env["KP_THREADS"], Path(env["EDITOR_SCENE"]).name) != ("1","600","1",scene+".txt"):
        raise ValueError(f"{stem}: environment differs")
    if engine == "box" and env.get("B3_SPLIT") != "1":
        raise ValueError(f"{stem}: split or sleep configuration")
    if {"B3_SLEEP", "KP_SLEEP"} & env.keys():
        raise ValueError(f"{stem}: unexpected sleep mode")
    if target is not None and info["input_sha256"].upper() != target:
        raise ValueError(f"{stem}: different KPSTATE1 file")
    loads = record["load_pct"]
    if len(loads) != 2 or any(load.keys() != {"cpu1", "cpu13"} or
            any(not 0 <= v <= 25 for v in load.values()) for load in loads):
        raise ValueError(f"{stem}: needs two quiet CPU 1/13 samples")
    for name, size in record["bytes"].items():
        if name != Path(name).name or size <= 0 or (stem.parent/name).stat().st_size != size:
            raise ValueError(f"{stem}: artifact size or name {name}")
    return record


def check_rotation(series):
    dates = [(datetime.fromisoformat(k["start_utc"]), datetime.fromisoformat(b["start_utc"])) for k,b in series]
    if len(dates) != len(ROUNDS) or any(k == b for k,b in dates):
        raise ValueError("missing paired starts")
    position = [k < b for k, b in dates]
    if any(i == j for i, j in zip(position, position[1:])):
        raise ValueError("paired launch order did not alternate between the five rounds")


def bench_times(stem):
    with stem.with_suffix(".frames").open(newline="") as f:
        frames = []
        for r, elapsed in csv.reader(f):
            dt = float(elapsed)
            if int(r) != len(frames) or not math.isfinite(dt) or dt <= 0:
                raise ValueError(f"{stem}: wrong index or elapsed frame")
            frames.append(dt)
    metrics = TIME.findall(stem.with_suffix(".log").read_text())
    if len(metrics) != 1 or len(frames) != FRAMES:
        raise ValueError(f"{stem}: missing frames or benchmark summary")
    given = tuple(map(float, metrics[0]))
    exact = sorted(frames)
    if any(abs(t-exact[i]) > .00050001 for t, i in zip(given, (FRAMES//2, FRAMES*99//100, -1))):
        raise ValueError(f"{stem}: summary and FRAME_TIMES_OUT diverge")
    return given, mean(frames)


def natural(root):
    images = json.loads((root/"baseline.done").read_text())
    control = {}
    lines = ["## Естественный ход, без измерителей стадий", "",
             "| Сцена | Метрика | K, мс | Box3D, мс | K / Box3D |", "|---|---|---:|---:|---:|"]
    for scene in SCENES:
        schedule = []
        values = {p: [] for p in ENGINES}
        for circle in ROUNDS:
            pair = []
            for p in ENGINES:
                stem = root / f"baseline-{circle}-{scene}-{p}"
                rec = receipt(stem, scene, p, images)
                pair.append(rec)
                values[p].append(bench_times(stem))
                sha = trace(stem.with_suffix(".log").read_text())
                scene_sha = rec["identity"]["scene_sha256"]
                if (scene, p) not in control:
                    control[scene, p] = dict(trace=sha, scene_sha=scene_sha, mean_ms=[])
                key = control[scene, p]
                if key["trace"] != sha or key["scene_sha"] != scene_sha:
                    raise ValueError(f"{stem}: natural trajectory changed")
                key["mean_ms"].append(values[p][-1][1])
            schedule.append(pair)
        check_rotation(schedule)
        for i, metric in enumerate(("медиана","p99","максимум")):
            k, b = [[v[0][i] for v in values[e]] for e in ENGINES]
            lines.append("| " + " | ".join((scene, metric, spelling(k), spelling(b), spelling([x/y for x,y in zip(k,b)]))) + " |")
    return control, lines+["", f"SHA-256 программ естественного хода — K `{images['ours']}`, Box3D `{images['box']}`.", ""]


def program(root, states, target, scene, source, engine, circle, prefix=""):
    stem = root / f"{prefix}{circle}-{scene}-{source}-{engine}"
    clock = rows(stem.with_suffix(".clock").read_text(), CLOCK)
    moving = int(stem.with_suffix(".bodies").read_text().strip())
    if moving != BODY_COUNT-1:
        raise ValueError(f"{stem}: expected 64 moving bodies")
    ours = engine == "ours"
    stages = stage_times(stem.with_suffix(".stages").read_text(), "flush" if ours else "box")
    counter = packing(stem.with_suffix(".packing")) if ours else stages
    if ours and any((s["manifolds"], s["rows"]) != (c["patches"], c["rows"]) for s, c in zip(stages, counter)):
        raise ValueError(f"{stem}: stage and solver counts disagree")
    if not ours and any(s["sat_hits"] > s["sat"] or s["rows"] < s["manifolds"] for s in stages):
        raise ValueError(f"{stem}: contradictory native SAT or contact counts")
    actual = stem.with_suffix(".readback")
    observed = states.read(actual, digest(actual))
    max_errors = [max(row[key] for row in clock) for key in ERRORS]
    rejected = [row["frame"] for row in clock if any(row[key] > limit for key, limit in ERRORS.items())]
    meta = dict(program=engine, bodies_moving=moving, pose_sha=target, readback_sha=observed,
                trace_sha=trace(stem.with_suffix(".log").read_text()), max_errors=max_errors, rejected=len(rejected),
                first_invalid_frame=rejected[0] if rejected else None)
    run = aggregate(meta, clock, stages, counter)
    if not ours:
        run.meta["stock_ms"]={name:math.fsum(s[name] for s in stages) for name in
                              ("pairs","collide","setup","prepare","bounce","store","transforms","tree")}
    run.meta["native_clock_gap"] = (run.wall-math.fsum(s["step"] for s in stages))/FRAMES if not ours else None
    run.meta["minimum_frame_pct"] = min(100*sum(group_times(s, ours).values())/c["step_ms"] for s, c in zip(stages, clock))
    return run


def reconcile_pair(scene, source, circle, pair):
    result = []
    for engine, r in zip(ENGINES, pair):
        covered = math.fsum(r.ms.values())
        den = math.fsum(r.ms[g] for g in DENOMINATED)
        result.append((scene, source, circle, engine, r.wall/FRAMES, covered/FRAMES, r.residual/FRAMES,
                       100*covered/r.wall, 100*den/r.wall, r.meta["minimum_frame_pct"], r.over,
                       r.max_excess, r.restore/FRAMES, r.meta["rejected"], r.meta["first_invalid_frame"], *r.meta["max_errors"],
                       r.meta["pose_sha"], r.meta["readback_sha"], r.meta["trace_sha"], r.count_digest))
    k, b = pair
    arithmetic = sum(attribution(k, b, g)[6] for g in GROUPS)+(k.residual-b.residual)/FRAMES
    if not math.isclose(arithmetic, (k.wall-b.wall)/FRAMES, rel_tol=1e-10, abs_tol=1e-10):
        raise ValueError(f"stage differences and independent clock do not reconcile: {scene} {source} {circle}")
    return result


def identity(scene, source, states, sequence):
    records = []
    for circle, pair in enumerate(sequence, 1):
        k, b = pair
        target = k.meta["pose_sha"]
        ks, bs = k.meta["readback_sha"], b.meta["readback_sha"]
        for label, left, right in (("input-k", target, ks), ("input-b", target, bs), ("k-b", ks, bs)):
            change, zeros, nbytes, nbits, inverted, maximum = states.compare(left, right)
            records.append((scene, source, circle, label, left, right, sum(change), sum(zeros),
                            nbytes, nbits, inverted, *maximum))
    return records


def stage_table(scene, source, sequence, atom_rows):
    lines = ["| Стадия | n K/кадр | n B/кадр | c K, нс | c B, нс | K, мс | B, мс | Δ, мс | Δ числа, мс | Δ цены, мс |",
             "|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|"]
    for group, (name, _) in GROUPS.items():
        results = [attribution(k, b, group) for k, b in sequence]
        for r, values in enumerate(results, 1):
            atom_rows.append((scene, source, r, group, UNIT[group], *values))
        cells = (spelling(series) for series in zip(*results))
        lines.append(f"| {name} ({UNIT[group]}) | " + " | ".join(cells) + " |")
    return lines


def section(scene, source, sequence, atom_rows):
    lines = [f"## {scene}, запись входных состояний {source}", "", *stage_table(scene, source, sequence, atom_rows),
             "", "| Движок | Чистый шаг, мс | Стадии, % | Стадии с единицей мельче кадра, % | Установка, мс |",
             "|---|---:|---:|---:|---:|"]
    for engine, runs in zip(ENGINES, zip(*sequence)):
        wall = [r.wall / FRAMES for r in runs]
        percent = [100*math.fsum(r.ms.values())/r.wall for r in runs]
        per_unit = [100*math.fsum(r.ms[g] for g in DENOMINATED)/r.wall for r in runs]
        restore = [r.restore / FRAMES for r in runs]
        lines.append("| " + " | ".join([engine, *map(spelling, (wall, percent, per_unit, restore))]) + " |")
    lines += ["", "| K − Box3D | мс на кадр, среднее [95 % ДИ] |", "|---|---:|"]
    for name, fn in (("Внешний шаг", lambda r: r.wall), ("Сумма стадий", lambda r: math.fsum(r.ms.values())),
                     ("Остаток", lambda r: r.residual)):
        lines.append(f"| {name} | {spelling([(fn(k)-fn(b))/FRAMES for k,b in sequence])} |")
    lines += ["", "Разница между внешним и внутренним таймерами Box3D на кадр, мс — " +
              spelling([b.meta["native_clock_gap"] for _, b in sequence]) + ".", "",
              "| Счётчик за кадр | K | Box3D | K − Box3D |", "|---|---:|---:|---:|"]
    for label, kc, bc in (("Положительные площадки", "patches", "manifolds"), ("Геометрические строки", "rows", "rows")):
        k = [k.counters[kc]/FRAMES for k, _ in sequence]
        b = [b.counters[bc]/FRAMES for _, b in sequence]
        lines.append("| " + " | ".join((label, spelling(k), spelling(b), spelling([x-y for x,y in zip(k,b)]))) + " |")
    return lines


def calibration(root):
    path = root / "clock-overhead.csv"
    if not path.is_file():
        return ["", "Калибровка стоимости одиночного вызова часов на CPU1 отсутствует.", ""]
    with path.open(newline="") as f:
        data = list(csv.DictReader(f))
    if [int(r["round"]) for r in data] != list(ROUNDS):
        raise ValueError(f"{path}: five rounds required")
    lines = ["## Стоимость часов, отдельный опыт на CPU1", "",
             "В таблице приведена разность с пустым циклом в том же круге. Граница K включает чтение steady_clock "
             "и разность соседних меток. Граница B использует нативную b3GetMillisecondsAndReset. Калибровка "
             "оценивает только чтение времени и сложение, стоимость этих часов остаётся в результатах полного шага.", "",
             "| Граница | нс на вызов [95 % ДИ] | Число границ | Оценка мкс/кадр [95 % ДИ] |", "|---|---:|---:|---:|"]
    for name, col, n in (("K, уведомления стадий", "k_ns", 163), ("Box3D, обязательные участки внутренних проходов", "b_ns", 162)):
        net = [float(row[col])-float(row["empty_ns"]) for row in data]
        if not all(map(math.isfinite, net)):
            raise ValueError(f"{path}: invalid calibration")
        lines.append(f"| {name} | {spelling(net)} | {n} | {spelling([v*n/1000 for v in net])} |")
    return [*lines, ""]


def captures(root, controls):
    images = json.loads((root/"capture.done").read_text())
    lines = ["## Влияние измерителя на естественном ходе", "",
             "Один диагностический захват на источник и пять обычных пусков. Разность длительностей включает "
             "код наблюдения и шум между запусками. Парного интервала для этой разности нет.", "",
             "| Сцена | Источник | Захват, чистый шаг, мс | Основа, среднее по кадрам пяти пусков, мс | Разница, мс |",
             "|---|---|---:|---:|---:|"]
    for scene in SCENES:
        for p in ENGINES:
            stem = root / f"capture-1-{scene}-{p}"
            rec = receipt(stem, scene, p, images)
            clock = rows(stem.with_suffix(".clock").read_text(), CLOCK)
            observed = trace(stem.with_suffix(".log").read_text())
            reference = controls[scene, p]
            if rec["identity"]["scene_sha256"] != reference["scene_sha"] or observed != reference["trace"]:
                raise ValueError(f"{stem}: capture changed natural TRACE or scene")
            t, baseline = mean(x["step_ms"] for x in clock), mean(reference["mean_ms"])
            lines.append(f"| {scene} | {p} | {t:.5f} | {baseline:.5f} | {t-baseline:+.5f} |")
    return [*lines, ""]


def checked_sequence(root, states, target, scene, source, instruments, scene_sha, checks):
    sequence = [[program(root, states, target, scene, source, p, r) for p in ENGINES] for r in ROUNDS]
    schedule = []
    for circle, pair in enumerate(sequence,1):
        recs = [receipt(root/f"{circle}-{scene}-{source}-{p}",scene,p,instruments,target) for p in ENGINES]
        if any(rec["identity"]["scene_sha256"] != scene_sha for rec in recs):
            raise ValueError(f"replay uses a different scene: {scene}")
        schedule.append(recs)
        checks.extend(reconcile_pair(scene,source,circle,pair))
    check_rotation(schedule)
    return sequence


def incomplete(sequence, name, inputs, stages, granularity):
    for index, engine in enumerate(ENGINES):
        runs = [pair[index] for pair in sequence]
        if len({(r.count_digest,r.meta["readback_sha"],r.meta["trace_sha"]) for r in runs}) != 1:
            raise ValueError(f"replay counters, readback or TRACE change for {name}/{engine}")
        if any(r.meta["rejected"] for r in runs):
            inputs.append(name+"/"+engine)
        if any(r.over or 1-r.residual/r.wall < .90 for r in runs):
            stages.append(name+"/"+engine)
        if any(math.fsum(r.ms[g] for g in DENOMINATED)/r.wall < .90 for r in runs):
            granularity.append(name+"/"+engine)


def analyze(root, state_dir, out, baseline, sample_images=None):
    states = States()
    atoms, checks, state_checks, sections = [], [], [], []
    failed_inputs, failed_stages, failed_atomic = [], [], []
    instruments = json.loads((root/"replay.done").read_text())
    if json.loads((state_dir/"capture.done").read_text()) != instruments:
        raise ValueError("capture and replay used different images")
    control, base_lines = natural(baseline)
    sections.extend(base_lines + captures(state_dir, control) + calibration(root))
    sections += [f"SHA-256 программ повтора — K `{instruments['ours']}`, Box3D `{instruments['box']}`.", ""]
    plain = {}
    for scene in SCENES:
        for source in ENGINES:
            path = state_dir / f"{scene}-{source}.kpstate"
            target = states.read(path, digest(path))
            sequence = checked_sequence(root,states,target,scene,source,instruments,control[scene,source]["scene_sha"],checks)
            plain[scene, source] = sequence
            state_checks.extend(identity(scene, source, states, sequence))
            incomplete(sequence,f"{scene}/{source}",failed_inputs,failed_stages,failed_atomic)
            sections.extend(section(scene, source, sequence, atoms) + [""])
    out.mkdir(exist_ok=True, parents=True)
    write_csv(out/"stage-atoms.csv", ("scene","source","round","group","unit",*METRICS), atoms)
    write_csv(out/"stage-closure.csv", ("scene","source","round","engine","step_ms","sum_ms","uncovered_ms",
              "coverage_pct","per_unit_pct","min_frame_pct","over_frames","max_excess_ms","restore_ms","invalid_inputs","first_invalid_frame",
              *ERRORS,"input_sha256","readback_sha256","trace_sha256","counter_sha256"), checks)
    write_csv(out/"state-identity.csv", ("scene","source","round","comparison","left_sha256","right_sha256",
              "different_f32","signed_zeros","different_bytes","different_bits","inverted_quaternions",*ERRORS), state_checks)
    from box3d_linux_gap import report as heldout
    sections.extend(heldout(out))
    if (root/"search-clock.done").exists() and (root/"search-count.done").exists():
        from box3d_linux_search_results import search_report
        sections.extend(search_report(root, states, plain, out))
    if sample_images:
        from box3d_linux_pc_results import pc_report
        sections.extend(pc_report(root,states,plain,out,sample_images))
    return write_report(out, sections, state_checks, failed_inputs, failed_stages, failed_atomic)


def write_report(out, sections, state_checks, failed_inputs, failed_stages, failed_atomic):
    cross = [row for row in state_checks if row[3] == "k-b"]
    cross_max = [max(r[i] for r in cross) for i in range(-4, 0)]
    bit_exact = sum(row[6] == 0 for row in cross)
    close = sum(all(x <= lim for x, lim in zip(row[-4:], ERRORS.values())) for row in cross)
    lines = ["Точная доля общих машинных инструкций в цене нормалей и трения внутри релаксации остаётся открытой.",
             "", "Две кучи, 600 кадров, 32 подшага. Для каждого источника KPSTATE1 и группы операций приведено среднее "
             "пяти парных кругов с 95 % интервалом Стьюдента (t = 2,776). Источник ours или box обозначает естественную "
             "траекторию, записанную до шага. При повторе обе программы читают один файл. Установка состояния вынесена за таймер.",
             "", "Проверка установки по внешним единицам для обеих программ в каждом кадре — " +
             ("нет, превышения в " + ", ".join(failed_inputs) if failed_inputs else "да") +
             ". Пределы по положению, хорде q с учётом знака, скорости и угловой скорости составляют 2·10⁻⁵ м, "
             "2·10⁻⁶, 2·10⁻⁴ м/с и 2·10⁻⁴ рад/с. Наибольшее прямое различие двух readback float32 по этим четырём величинам — " +
             " / ".join(f"{x:.5g}" for x in cross_max) + f". Прямое сравнение K/B попало в те же пределы в {close}/{len(cross)} парах. "
             f"Побитно совпали {bit_exact}/{len(cross)} пар readback. Внутренние кэши и импульсы каждый движок ведёт сам.",
             "", "Покрытие независимого времени шага суммой стадий ≥90 % в каждом круге без превышения внешнего таймера "
             "за пределами округления в отдельном кадре — " + ("нет, см. " + ", ".join(failed_stages) if failed_stages else "да") + ".",
             "", "После исключения двух групп с ценой на кадр (поиск и завершение) покрытие ≥90 % в каждом круге — " +
             ("нет, см. " + ", ".join(failed_atomic) if failed_atomic else "да") + ". Процент оставшихся стадий включает смешанные операции. "
             "Это верхняя граница доли, которую эта серия вообще может распределить мельче кадра.",
             "", "Для одной группы c = сумма её времени / сумма единиц n за круг. Вклад изменения числа равен "
             "(nK − nB)cB, вклад изменения цены — nK(cK − cB). Для строк решателя это эффективная цена на геометрическую строку "
             "за подшаг, включая накладные расходы, пустые полосы и общие ограничения площадки. Геометрические строки получены "
             "из решённых площадок K и публичных данных о контактах Box3D при выключенном сне. Родительские таймеры и splitIslands "
             "Box3D в сумму не входят. Установка поз Box3D может переместить работу обновления внешних прокси за границу шага.",
             "", *sections]
    (out/"common-stage-atoms.md").write_text("\n".join(lines) + "\n", encoding="utf-8")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", type=Path, help="каталог <r>-<сцена>-<источник>-<движок>.clock и соседних файлов")
    parser.add_argument("output", type=Path, help="каталог таблиц и отчёта")
    parser.add_argument("--states", type=Path, help="каталог <сцена>-<источник>.kpstate, по умолчанию runs")
    parser.add_argument("--baseline", type=Path, help="каталог baseline-<r>-<сцена>-<движок>, по умолчанию runs")
    parser.add_argument("--sample-images", type=Path, help="каталог двух ELF и pc-images.json для полной серии sample")
    parser.add_argument("--baseline-only", action="store_true", help="сверить и вывести только естественный ход")
    args = parser.parse_args()
    if args.baseline_only:
        args.output.mkdir(exist_ok=True, parents=True)
        _, lines = natural(args.baseline or args.runs)
        (args.output/"baseline.md").write_text("\n".join(lines), encoding="utf-8")
    else:
        analyze(args.runs, args.states or args.runs, args.output, args.baseline or args.runs,args.sample_images)
