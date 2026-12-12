"""Выборка RIP на собственном потоке решателя. Метка фазы отделяет неоднозначные инструкции релаксации."""
import csv
import json
import os
import re
import subprocess
from bisect import bisect_right
from collections import Counter, defaultdict
from pathlib import Path

from box3d_atom_results import ENGINES, FRAMES, ROUNDS, SCENES, SUBSTEPS
from box3d_linux_atoms import check_rotation, digest, program, receipt, spelling, write_csv
from box3d_solver_atoms import NATIVE_SCALAR, NATIVE_WIDE, RANGES


# Проверенные номера строк относятся к сравниваемым исходникам Linux.
LINUX_LINES = {"ours":{"ContactKernel.h":"20adacdf8a3b73d13bb7f3d7b1715d2923db70b228f7def9ec9a782636a785fc",
                       "Wide.cpp":"3f6628555a727ca5a2ed23e3ac99ae321b93b30834fbd310ae22bce00637e536",
                       "ShapePairs.cpp":"4b815282c25dcfbf29926142ea5b6644efb11f4e8a5e5d14c8ecb0a7eafd7c79",
                       "ContactPair.cpp":"da3f166467d9e310266e51f0161f2699537a064cad80bfb54acdf4ed2f93d593",
                       "HullVsHullAlgorithm.cpp":"44ae81c14b3114f10f9841be06ea39aad4b52c113a512fc9e575499132b48555",
                       "Continuous.cpp":"dcf8fc8c128702242c5c87f117ecc6cad37e7fdb11ea681a851a743b67e0baf5"},
               "box":{"contact_solver.c":NATIVE_SCALAR,"contact_solver_wide.inl":NATIVE_WIDE,
                      "convex_manifold.c":"f5246950ed876170dd8dd5c1314d6ae1cd19f843b38a2463c7003358e1ea5ba7",
                      "manifold.c":"e7fda02419fe48c194ef72effcc481e2dfb6953f95fa30eac67351f268bdb1a4",
                      "solver.c":"aa756b49d6ba1822f38c23fd0df97b3bc7c09d68993f796c298108a7984945ee",
                      "solver.h":"58488a69f0daa2acfc6ab1a62fc409fd1dcff830fb439750cf474fac25e1d551"}}
# У обоих входов 769 частей `part hull ... radius 0`. BodyMaker не размечает их как призмы рельефа.
HULL_SCENES = {"heap-64":"715c88111fa4734b5a1c200626bb1f37c99533fb7e88f10f7455a2aaa02b527b",
               "heapb-64":"898946514b27c4e456b1987911b9f4484401ce20d3d11e5f204155d2a74efadf"}


def symbol_intervals(exe, stack):
    missing = [pc for pc,chain in stack.items() if not any(name!="??" for _,_,name in chain)]
    if not missing:
        return
    output = subprocess.check_output(["nm","-nS","-C","--defined-only",str(exe)],
                                     env={**os.environ,"LC_ALL":"C"},text=True)
    symbols = defaultdict(list)
    for line in output.splitlines():
        match = re.match(r"^([\da-fA-F]+)\s+([\da-fA-F]+)\s+[twTW]\s+(.+)$",line)
        if match:
            symbols[int(match[1],16)].append((int(match[2],16),match[3]))
    starts = sorted(symbols)
    for pc in missing:
        index = bisect_right(starts,pc)-1
        if index<0: continue
        start = starts[index]
        names = {name for size,name in symbols[start] if pc<start+size}
        if len(names)==1:
            stack[pc]=[("??",0,names.pop())]


def symbols(exe, addresses):
    offsets = sorted(addresses)
    values = subprocess.run(["addr2line","-afiC","-e",str(exe)], input="".join(f"0x{x:x}\n" for x in offsets),
                            env={**os.environ,"LC_ALL":"C"},capture_output=True,text=True,check=True).stdout.splitlines()
    stack, pc = {}, None
    it = iter(values)
    for entry in it:
        if re.fullmatch(r"0x[\da-fA-F]+",entry):
            pc = int(entry,16)
            stack[pc] = []
            continue
        location = next(it)
        match = re.match(r"^(.*?):(\d+)(?:\s|$)",location)
        stack[pc].append((Path(match[1]).name if match else "??",int(match[2]) if match else 0,entry))
    if list(stack) != offsets:
        raise ValueError(f"addresses from addr2line differ for {exe}")
    symbol_intervals(exe,stack)
    return stack


def label(stack, engine):
    files = {"ContactKernel.h"} if engine == "ours" else {"contact_solver.c","contact_solver_wide.inl"}
    names = {group for f,l,_ in stack if f in files for a,b,group in RANGES[f] if a <= l <= b}
    if len(names) == 1:
        return names.pop()
    return "shared"


def records(path):
    meta = json.loads(Path(str(path)+".meta.json").read_text())
    cpu_path = Path(str(path)+".cpu.csv")
    with cpu_path.open(newline="") as f:
        cpu = list(csv.DictReader(f))
    if [int(x["frame"]) for x in cpu] != list(range(FRAMES)) or any(int(x["step_thread_cpu_ns"])<=0 for x in cpu):
        raise ValueError(f"{cpu_path}: incomplete CPU time")
    total_ns = sum(int(x["step_thread_cpu_ns"]) for x in cpu)
    by_phase = [Counter(),Counter()]
    with path.open(newline="") as f:
        reader = csv.DictReader(f)
        if reader.fieldnames != ["frame","pc","module","offset","relax"]:
            raise ValueError(f"{path}: missing phase or unknown sample format")
        for row in reader:
            f,phase = int(row["frame"]),int(row["relax"])
            if not 0 <= f < FRAMES or phase not in (0,1):
                raise ValueError(f"{path}: invalid PC gate")
            site = int(row["offset"],16) if row["module"]=="[exe]" else ("external",row["module"])
            by_phase[phase][site] += 1
    if (sum(part.total() for part in by_phase)!=meta["samples_in_step"] or meta["buffer_dropped"] or meta["foreign_signals"]
            or meta["clock"]!="CLOCK_THREAD_CPUTIME_ID" or meta["period_us"]!=1000):
        raise ValueError(f"{path}: incomplete sample series or wrong timer")
    return dict(sites=by_phase[1], phases=by_phase, meta=meta, cpu_ns=total_ns)


def separate(s, symbol_map, engine, run, plain):
    count = Counter()
    for site, n in s["sites"].items():
        count[label(symbol_map.get(site,()),engine)] += n
    # Верхние границы каждой отдельной доли включают весь общий участок, поэтому складывать их нельзя.
    shared = count["shared"] + count["normal_load_and_lever"]
    friction = sum(count[k] for k in ("tangent","rolling","twist"))
    normal = count["normal"]
    if count.total() != normal+friction+shared:
        raise ValueError("PC categories are not disjoint")
    total = s["meta"]["samples_in_step"]
    if min(total,count.total())<=0:
        raise ValueError("no samples within relaxation")
    ns_per_sample = s["cpu_ns"]/total
    values = []
    for k,n,den in (("normal",normal,run.count["relax"]),("friction",friction,run.count["prepare"]*SUBSTEPS)):
        lower, upper = ns_per_sample*n, ns_per_sample*(n+shared)
        values.append((k,den/FRAMES,n,shared,lower/(FRAMES*1e6),upper/(FRAMES*1e6),lower/den,upper/den))
    summary = (total,count.total(),normal,count["normal_load_and_lever"],count["tangent"],count["twist"],count["rolling"],
               count["shared"],s["meta"]["timer_overruns"],s["meta"]["signals_outside_step"],s["cpu_ns"]/(FRAMES*1e6),
               run.wall/FRAMES,plain.wall/FRAMES,run.wall/plain.wall)
    return summary, values


def run_series(root, states, source, scene, sequence, images):
    all_runs = {p:[] for p in ENGINES}
    order = []
    for r, pair in enumerate(sequence,1):
        launches = []
        for p,base in zip(ENGINES,pair):
            stem = root/f"sample-{r}-{scene}-{source}-{p}"
            target = base.meta["pose_sha"]
            launches.append(receipt(stem,scene,p,images,target))
            if launches[-1]["identity"]["scene_sha256"].lower()!=HULL_SCENES[scene]:
                raise ValueError(f"{stem}: unverified shape types for geometry call attribution")
            run = program(root,states,target,scene,source,p,r,prefix="sample-")
            if (run.meta["trace_sha"],run.meta["readback_sha"],run.count_digest) != (base.meta["trace_sha"],base.meta["readback_sha"],base.count_digest):
                raise ValueError(f"{stem}: sampling changed trace, restored input or contact counts")
            result = records(stem.with_suffix(".pc.csv"))
            if str(result["meta"]["phase_us"])!=launches[-1]["identity"]["env"]["KP_SAMPLE_PHASE_US"]:
                raise ValueError(f"{stem}: sample phase changed")
            all_runs[p].append((result,run,base))
        order.append(launches)
    check_rotation(order)
    for p,data in all_runs.items():
        if len({s["meta"]["phase_us"] for s,_,_ in data}) != len(ROUNDS):
            raise ValueError(f"{scene}: sample phase did not rotate for {p}")
    return all_runs


def verify_line_sources(build, engine):
    options = build[engine]["objects"][0]["commands"]
    tu = Path(options[options.index("-c")+1])
    root = Path(__file__).resolve().parents[2]
    roots = (tu.parent,root/"src/dynamics/box_step",root/"src/collision",root/"src/collision/narrowphase") if engine=="ours" else (
        tu.parent,root/"research/refs/box3d/src",root.parents[2]/"research/refs/box3d/src")
    for name, expected in LINUX_LINES[engine].items():
        path = next((d/name for d in roots if (d/name).is_file()), None)
        if path is None or digest(path).lower()!=expected:
            raise ValueError(f"frozen line ranges differ or source is absent: {name}")


def pc_report(root, states, plain, out, exes):
    images = json.loads((root/"sample.done").read_text())
    build = json.loads((exes/"pc-images.json").read_text())
    seen = {}
    scans = {}
    for p in ENGINES:
        if images[p].upper()!=digest(exes/p) or build[p]["sha256"]!=images[p]:
            raise ValueError(f"solver sample executable differs: {exes/p}")
        verify_line_sources(build,p)
        seen[p] = set()
    for scene in SCENES:
        for source in ENGINES:
            data = run_series(root,states,source,scene,plain[scene,source],images)
            scans[scene,source] = data
            for p in ENGINES:
                for s,_,_ in data[p]:
                    for phase in s["phases"]:
                        seen[p].update(x for x in phase if isinstance(x,int))
    maps = {p:symbols(exes/p,seen[p]) for p in ENGINES}
    from box3d_linux_pc_switch import mark
    dispatch=mark(exes/"box",maps["box"])
    (out/"pc-block-map.json").write_text(json.dumps(dispatch,indent=2)+"\n")
    from box3d_linux_pc_whole import whole_report
    search_ok = all((root/f"search-{v}.done").is_file() for v in ("clock","count"))
    return write_results(scans,maps,out,build) + whole_report(root,scans,maps,out,search_ok)


def sample_coverage(stats):
    lines = ["### Покрытие выборкой и цена прибора", "",
             "Для каждой пары взято отношение внешнего времени шага с выборкой к повтору plain на том же входе. "
             "Колонка потерь считает переполнения таймера. Доля явно распознанных адресов относится к сигналам внутри релаксации. "
             "Проценты от CPU-времени этого прибора и настенные интервалы маршрутов поиска измерены в разных процессах.", "",
             "| Сцена / источник / движок | Выборок/прогон | Из них в relax | Однозначно среди relax, % | Потеряно срабатываний таймера | CPU шага, мс/кадр | Шаг с выборкой / plain |",
             "|---|---:|---:|---:|---:|---:|---:|"]
    grouped = defaultdict(list)
    for scene,src,_,p,total,relax,normal,_,tangent,twist,rolling,_,over,_,cpu,_,_,ratio in stats:
        known = 100*(normal+tangent+twist+rolling)/relax
        grouped[scene,src,p].append((total,relax,known,over,cpu,ratio))
    for key, values in grouped.items():
        lines.append("| "+" | ".join(("/".join(key),*(spelling(col) for col in zip(*values))))+" |")
    return [*lines,""]


def write_results(scans,maps,out,build):
    lines = ["## Выборка счётчика команд внутри релаксации", "",
             "Один поток, время CLOCK_THREAD_CPUTIME_ID, период 1000 мкс, пять начальных фаз. При прерывании "
             "сохранён RIP, а в момент записи выставлена метка текущей фазы. Метка K охватывает интервал между сигналами "
             "Motion и Friction. Метка Box3D охватывает convex, mesh-wide и overflow вызовы relax на блок. "
             "Общая запись скоростей, неразрешённые строки DWARF и накопление нормальной нагрузки для трения "
             "оставлены в отдельной группе.", "",
             "В каждом круге одна выборка получает вес, равный суммарному времени потока в шаге, делённому на число "
             "выборок внутри шага. Нижняя оценка включает однозначные RIP, верхняя добавляет все общие адреса релаксации. "
             "Это границы классификации наблюдавшихся отсчётов. Каждая из них имеет отдельный 95 % интервал по пяти кругам. "
             "Ноль отсчётов оставляет возможной малую ненулевую стоимость. Время нормалей дано на геометрическую строку "
             "за подшаг, трения с кручением и качением — на положительную площадку за подшаг.", ""]
    stats, bounds = [], []
    for (scene,source), engines in scans.items():
        lines += [f"### {scene}, источник {source}", "",
                  "| Движок и операция | CPU мс/кадр, нижняя оценка | Верхняя оценка | нс/ед., нижняя оценка | Верхняя оценка |",
                  "|---|---:|---:|---:|---:|"]
        for p,data in engines.items():
            operation = defaultdict(list)
            for r,(s,run,base) in enumerate(data,1):
                summary, values = separate(s,maps[p],p,run,base)
                stats.append((scene,source,r,p,*summary))
                for v in values:
                    bounds.append((scene,source,r,p,*v))
                    operation[v[0]].append(v[4:])
            for key, values in operation.items():
                lines.append("| "+" | ".join((f"{p}, {key}",*(spelling(col) for col in zip(*values))))+" |")
        lines.append("")
    write_csv(out/"pc-counts.csv",("scene","source","round","engine","step_samples","relax_samples","normal",
              "load_lever","tangent","twist","rolling","shared","timer_overruns","outside_step","cpu_ms",
              "sampled_wall_ms","plain_wall_ms","sampled_plain_ratio"),stats)
    write_csv(out/"pc-attribution.csv",("scene","source","round","engine","operation","n_frame","assigned_samples",
              "ambiguous_samples","lower_cpu_ms","upper_cpu_ms","lower_cpu_ns_per_unit","upper_cpu_ns_per_unit"),bounds)
    address_rows = ((p,hex(addr),label(stack,p),json.dumps(stack,ensure_ascii=False)) for p in ENGINES for addr,stack in maps[p].items())
    write_csv(out/"pc-symbols.csv",("engine","elf_offset","group","inlined_chain"),address_rows)
    lines.extend(sample_coverage(stats))
    for p in ENGINES:
        kept = [x["member"] for x in build[p]["objects"] if x["text_and_relocations_equal"]]
        lines.append(f"{p}, SHA-256 `{build[p]['sha256']}`. Сверены инструкции и релокации отладочных объектов: "+", ".join(kept)+".")
    return [*lines,""]
