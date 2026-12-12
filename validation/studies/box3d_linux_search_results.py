"""Маршруты живых кандидатов, внутренние измерители и их цена на том же KPSTATE1."""
import csv
import json
import math
import re
from collections import Counter, defaultdict
from functools import lru_cache
from pathlib import Path

from box3d_atom_results import ENGINES, FRAMES, ROUNDS, SCENES
from box3d_linux_atoms import DENOMINATED, check_rotation, digest, program, receipt, spelling, write_csv
from box3d_linux_search_budget import budget_report, budget_rows


ROUTES = {
    "reject": ("filtered","sphere_reject","far_certificate","disjoint"),
    "recycle_empty": ("recycle_empty",), "recycle_positive": ("recycle_positive",),
    "fresh_empty": ("fresh_empty","sat_hit_empty","sat_full_empty"),
    "fresh_positive": ("fresh_positive","sat_hit_positive","sat_full_positive"),
}
CANDIDATES = {name for family in ROUTES.values() for name in family}
DETAIL = {"proxy_update","broad_update","plane_test","gjk_distance","hull_manifold","sat_faces","sat_edges",
          "face_clip","sat_combined","input_candidates","gjk_far","gjk_near"}
LABEL = {"reject":"Отброшен до построения", "recycle_empty":"Перенос пустой площадки",
         "recycle_positive":"Перенос положительной площадки", "fresh_empty":"Свежая обработка, пусто",
         "fresh_positive":"Свежая обработка, есть точки"}


def route_totals(path, timed):
    n, ns, keys, frame = Counter(), Counter(), set(), -1
    candidate_n = candidate_ns = input_n = loop_ns = 0
    expected = CANDIDATES | DETAIL | {"candidate_loop"}
    with path.open(newline="") as f:
        parts = csv.DictReader(f)
        if parts.fieldnames != ["frame","level","operation","calls","ns"]:
            raise ValueError(f"{path}: unknown search schema")
        for row in parts:
            at, op = int(row["frame"]), row["operation"]
            if at != frame:
                if at != frame+1 or (frame >= 0 and (keys != expected or candidate_n != input_n or candidate_ns > loop_ns)):
                    raise ValueError(f"{path}: frame route census or intervals at {frame}")
                keys, frame = set(), at
                candidate_n = candidate_ns = input_n = loop_ns = 0
            count, time = int(row["calls"]), int(row["ns"])
            level = "candidate" if op in CANDIDATES else ("detail" if op in DETAIL else "loop")
            if op in keys or row["level"] != level or min(count,time) < 0 or (time and (not timed or not count)):
                raise ValueError(f"{path}: invalid {op} at {frame}")
            keys.add(op)
            n[op] += count
            ns[op] += time
            if level == "candidate":
                candidate_n += count
                candidate_ns += time
            if op == "input_candidates":
                input_n = count
            if op == "candidate_loop":
                loop_ns = time
    if frame != FRAMES-1 or keys != expected or candidate_n != input_n or candidate_ns > loop_ns:
        raise ValueError(f"{path}: incomplete final census")
    return n,ns


def read_version(root, states, scene, source, p, r, version, plain, images):
    stem = root / f"search-{version}-{r}-{scene}-{source}-{p}"
    target = plain.meta["pose_sha"]
    rec = receipt(stem, scene, p, images, target)
    run = program(root, states, target, scene, source, p, r, prefix=f"search-{version}-")
    if any(run.meta[key] != plain.meta[key] for key in ("pose_sha","readback_sha","trace_sha")) or run.count_digest != plain.count_digest:
        raise ValueError(f"{stem}: instrumentation changed decoded state, answer or constraint counts")
    timed = version == "clock"
    if rec["identity"]["env"]["KP_ATOM_SEARCH_CLOCK"] != str(int(timed)):
        raise ValueError(f"{stem}: invalid timing mode")
    n,ns = route_totals(stem.with_suffix(".search.csv"), timed)
    if timed:
        cal = re.findall(r"^empty_recorded_ns=([\d.]+) complete_call_ns=([\d.]+) samples=(\d+)$",
                         stem.with_suffix(".log").read_text(), re.M)
        if len(cal)!=1 or int(cal[0][2])!=10000:
            raise ValueError(f"{stem}: missing matched empty-clock calibration")
        run.meta["empty_ns"],run.meta["complete_ns"] = map(float,cal[0][:2])
        if p=="ours":
            run.meta["parts"] = shape_count(rec["identity"]["env"]["EDITOR_SCENE"],rec["identity"]["scene_sha256"])
    return rec, run, n, ns


@lru_cache(maxsize=8)
def shape_count(path, expected):
    path = Path(path)
    if not path.is_file():
        local = Path(__file__).resolve().parents[2]/"build/remote/input"/path.name
        if not local.is_file():
            return None
        path = local
    if digest(path).lower()!=expected.lower():
        raise ValueError(f"{path}: scene file changed since run")
    words = path.read_text().split()
    words = words[:words.index("world")] if "world" in words else words
    n=words.count("placement")
    if n<=0 or n!=words.count("part") or words.count("body")!=65:
        raise ValueError(f"{path}: cannot establish input shape exposure")
    return n


def sum_route(data, family):
    return sum(data[op] for op in family)


def contribution(left, right, keys):
    nk, tk = (sum_route(v, keys) for v in left)
    nb, tb = (sum_route(v, keys) for v in right)
    ck, cb = (tk/nk if nk else None), (tb/nb if nb else None)
    delta = (tk-tb)/(FRAMES*1e6)
    work = (nk-nb)*cb/(FRAMES*1e6) if nb else None
    cost = nk*(ck-cb)/(FRAMES*1e6) if nk and nb else (0 if not nk and nb else None)
    if work is not None and not math.isclose(delta, work+cost, abs_tol=1e-10):
        raise ValueError("unbalanced route attribution")
    return nk/FRAMES,nb/FRAMES,ck,cb,tk/(FRAMES*1e6),tb/(FRAMES*1e6),delta,work,cost


def coverage(run, ns):
    # На этом же исполняемом файле каждая route посчитана внутри search. Вложенные detail здесь исключены.
    route_ms = sum_route(ns, CANDIDATES)/1e6
    search_ms = run.ms["search"]
    if route_ms > search_ms + FRAMES*.00001:
        raise ValueError("sum of candidate spans exceeds enclosing search")
    normalized = sum(run.ms[g] for g in DENOMINATED)
    separate = normalized-run.ms["prepare"]-run.ms["relax"]
    return (100*route_ms/run.wall, 100*route_ms/search_ms if search_ms else 0,
            100*(normalized+route_ms)/run.wall, 100*(separate+route_ms)/run.wall)


def scene_series(root, states, scene, source, sequence, images, tables):
    contribution_rows = defaultdict(list)
    stage = {e: [] for e in ENGINES}
    schedule = {v: [] for v in images}
    for r, pair in enumerate(sequence,1):
        measured = []
        for version in images:
            group = [read_version(root,states,scene,source,p,r,version,v,images[version]) for p,v in zip(ENGINES,pair)]
            measured.append(group)
            schedule[version].append([s[0] for s in group])
        left_right = []
        for i, (p, plain) in enumerate(zip(ENGINES,pair)):
            _, counts, cn, _ = measured[0][i]
            _, timed, n, ns = measured[1][i]
            if cn != n:
                raise ValueError(f"timing changed integer search calls in {scene}/{source}/{p}/{r}")
            left_right.append((n,ns))
            values = (plain.wall/FRAMES, counts.wall/FRAMES, timed.wall/FRAMES, plain.ms["search"]/FRAMES,
                      counts.ms["search"]/FRAMES, timed.ms["search"]/FRAMES, *coverage(timed,ns))
            stage[p].append(values)
            tables["closure"].append((scene,source,r,p,*values))
            scopes = sum(n.values())-n["input_candidates"]
            tables["budget"].append((scene,source,r,p,timed.wall,budget_rows(p,timed,n,ns,ROUTES)))
            tables["clocks"].append((scene,source,r,p,timed.meta["empty_ns"],timed.meta["complete_ns"],
                                     scopes/FRAMES,timed.meta["complete_ns"]*scopes/(FRAMES*1e6)))
            for op in n:
                level = "candidate" if op in CANDIDATES else ("loop" if op == "candidate_loop" else "detail")
                tables["detail"].append((scene,source,r,p,level,op,n[op]/FRAMES,ns[op]/(1e6*FRAMES),ns[op]/n[op] if n[op] else None))
        for name, keys in ROUTES.items():
            values = contribution(*left_right, keys)
            contribution_rows[name].append(values)
            tables["route"].append((scene,source,r,name,*values))
    for v in images:
        check_rotation(schedule[v])
    return contribution_rows, stage


def present(scene, source, contribution_rows, stage):
    lines = [f"### {scene}, источник {source}", "",
             "| Исход обработки кандидата | n K/кадр | n B/кадр | c K, нс | c B, нс | K, мс | B, мс | Δ, мс | Δ числа, мс | Δ цены, мс |",
             "|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|"]
    for name, triples in contribution_rows.items():
        lines.append("| " + " | ".join((LABEL[name], *(spelling(v) for v in zip(*triples)))) + " |")
    lines += ["", "| Движок | Шаг plain, мс | Шаг count, мс | Шаг clock, мс | Поиск plain, мс | Поиск count, мс | Поиск clock, мс |",
              "|---|---:|---:|---:|---:|---:|---:|"]
    for p, values in stage.items():
        cols = list(zip(*values))
        lines.append("| " + " | ".join((p, *(spelling(v) for v in cols[:6]))) + " |")
    lines += ["", "| Движок | Кандидаты / шаг, % | Кандидаты / поиск, % | Кандидаты + стадии с единицей мельче кадра / шаг, % "
              "| После исключения смешанных подготовки и релаксации, % |", "|---|---:|---:|---:|---:|"]
    for p, vals in stage.items():
        lines.append("| " + " | ".join((p, *(spelling(v) for v in list(zip(*vals))[6:]))) + " |")
    return [*lines, ""]


def clock_calibration(rows):
    lines = ["### Калибровка вложенных часов", "",
             "Каждый процесс до шага замерил 10 000 пустых пар отметок. Последняя колонка умножает цену "
             "полного пустого вызова на число включённых интервалов, в том числе вложенных.", "",
             "| Сцена / источник / движок | Пустой интервал, нс | Полный вызов, нс | Участков/кадр | Оценка цены часов, мс/кадр |",
             "|---|---:|---:|---:|---:|"]
    grouped = defaultdict(list)
    for scene,source,_,p,*cal in rows:
        grouped[scene,source,p].append(cal)
    for key, data in grouped.items():
        lines.append("| " + " | ".join(("/".join(key),*(spelling(v) for v in zip(*data)))) + " |")
    return [*lines,""]


def search_report(root, states, plain, out):
    images = {v: json.loads((root/f"search-{v}.done").read_text()) for v in ("count","clock")}
    if images["clock"] != images["count"]:
        raise ValueError("different search-clock and search-count executables")
    lines = ["## Живой поиск в отдельной сборке", "",
             "Сравнены целые счётчики, SHA записанного обратно KPSTATE1 и TRACE с plain. Пять попеременных пар K/B "
             "проведены внутри каждого режима. Между сериями plain, count и clock возможен дрейф нагрузки. Раскладка времени "
             "кандидатов относится к clock. Свежая площадка здесь означает выход narrow-phase до подготовки решателя. "
             "Класс результата кандидата может содержать несколько примитивов. Верхние вложенные таймеры и внутренние GJK/SAT/отсечение приведены в search-detail.csv "
             "отдельно. Цены поиска из диагностического запуска в чистое время не подставлялись.", "",
             f"SHA-256 приборов поиска — K `{images['clock']['ours']}`, Box3D `{images['clock']['box']}`.", ""]
    tables = {k: [] for k in ("route","detail","closure","clocks","budget")}
    for scene in SCENES:
        for source in ENGINES:
            series, stage = scene_series(root,states,scene,source,plain[scene,source],images,tables)
            lines.extend(present(scene,source,series,stage))
    fields = ("scene","source","round")
    write_csv(out/"search-contributions.csv", (*fields,"route","n_k","n_b","c_k_ns","c_b_ns","k_ms","b_ms",
              "delta_ms","number_ms","cost_ms"), tables["route"])
    write_csv(out/"search-detail.csv", (*fields,"engine","level","operation","n_frame","ms_frame","ns_per_call"),tables["detail"])
    write_csv(out/"search-closure.csv", (*fields,"engine","plain_ms","count_ms","clock_ms","plain_search_ms","count_search_ms",
              "clock_search_ms","candidate_step_pct","candidate_search_pct","counted_pct","without_prepare_relax_pct"),tables["closure"])
    write_csv(out/"search-clock-cost.csv", (*fields,"engine","empty_recorded_ns","complete_call_ns","timed_spans_frame",
              "estimated_clock_ms_frame"),tables["clocks"])
    lines.extend(clock_calibration(tables["clocks"]))
    lines.extend(budget_report(tables["budget"],out))
    mixed = sum(row[-2] >= 90 for row in tables["closure"])
    separate = sum(row[-1] >= 90 for row in tables["closure"])
    lines += [f"Покрытие ≥90 % живыми кандидатами и стадиями с единицами мельче кадра достигнуто в {mixed}/40 повторов. "
              f"После исключения двух смешанных стадий этот порог достигнут в {separate}/40 повторов. "
              "Числа проверены относительно чистой границы step исполняемого файла с включёнными внутренними часами. "
              "Для отдельных цен остаются общие участки подготовки и раскраски, нормалей и трения, а также кандидаты, "
              "внутри обработки которых исполняется несколько примитивов.", ""]
    return lines
