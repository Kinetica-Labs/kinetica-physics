#!/usr/bin/env python3
"""Куда уходит кадр карты и почему: обмены ЦП ↔ карта, ожидания процессора, время по ядрам (Nsight Systems) и то, во что
упирается каждое тяжёлое ядро, — по аппаратным счётчикам (Nsight Compute).

    python validation/gpu_profile.py [--top 3] [--load] [--reference "команда"] [--out каталог] -- программа аргументы…

Программа — любая на CubeSystem (gpu-cubes, compare-gpu, gpu-show): кадр начинается ядром cubeFrameStart. Сцену задают её
аргументы и окружение (KP_SCENE=shapes). Разбираются кадры последней трети прогона — после посадки тел.
--top N — счётчики Nsight Compute для N самых дорогих ядер (0 — без них): у каждого берётся самый долгий запуск среднего
кадра. --load — загрузка карты вычислениями: все запуски среднего кадра под счётчиками команд — какую долю команд, которые
карта могла бы выполнить за кадр, она выполнила. --reference — программа сравнения на той же сцене (Box3D): её «мс на кадр»
встаёт рядом.
KP_NSYS, KP_NCU — пути к nsys и ncu, если их нет в PATH и в C:\\Program Files\\NVIDIA Corporation.
Числа читаются из базы nsys и отчёта ncu напрямую: печать самих программ ломается на локали с запятой.
Последняя строка вывода — JSON со всеми числами.
"""
import argparse
import glob
import json
import os
import re
import shutil
import sqlite3
import statistics
import subprocess
import sys
from collections import defaultdict
from pathlib import Path

FRAME_START = "cubeFrameStart"
KERNELS = """select k.start, k.end, s.value, k.gridX * k.gridY * k.gridZ * k.blockX * k.blockY * k.blockZ
             from CUPTI_ACTIVITY_KIND_KERNEL k join StringIds s on s.id = k.shortName order by k.start"""
COPIES = """select m.start, m.end, m.bytes, m.copyKind, r.end - r.start
            from CUPTI_ACTIVITY_KIND_MEMCPY m left join CUPTI_ACTIVITY_KIND_RUNTIME r on r.correlationId = m.correlationId"""
CALLS = """select s.value, r.start, r.end - r.start from CUPTI_ACTIVITY_KIND_RUNTIME r join StringIds s on s.id = r.nameId"""
TO_DEVICE, TO_HOST = 1, 2  # copyKind у CUPTI
STALLS = {"long_scoreboard": "ждёт память", "lg_throttle": "очередь обращений к памяти полна", "short_scoreboard": "ждёт общую память",
          "mio_throttle": "очередь общей памяти полна", "wait": "задержка команды", "barrier": "барьер блока",
          "branch_resolving": "ветвление", "not_selected": "не выбран планировщиком", "math_pipe_throttle": "конвейер счёта занят",
          "imc_miss": "промах кэша постоянных", "no_instruction": "нет команды"}


def tool(name, variable):
    """Путь к nsys или ncu: переменная окружения, PATH, затем установка NVIDIA; None — программы нет."""
    found = os.environ.get(variable) or shutil.which(name)
    if not found:
        hits = sorted(glob.glob(rf"C:\Program Files\NVIDIA Corporation\**\{name}.exe", recursive=True))
        found = hits[-1] if hits else None
    return found


def trace(nsys, command, out):
    """Прогон программы под Nsight Systems; ответ — база SQLite со следом CUDA."""
    report, base = out / "trace.nsys-rep", out / "trace.sqlite"
    subprocess.run([nsys, "profile", "--trace=cuda", "--sample=none", "--cpuctxsw=none", "--force-overwrite", "true", "-o", str(out / "trace"), *command],
                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, check=True)
    subprocess.run([nsys, "export", "--type", "sqlite", "--force-overwrite", "true", "--output", str(base), str(report)],
                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, check=True)
    return sqlite3.connect(base)


def window_of(kernels):
    """Кадры последней трети прогона: номера первого и последнего, их начало и конец, нс."""
    starts = [start for start, _, name, _ in kernels if name == FRAME_START]
    if len(starts) < 6:
        raise SystemExit(f"кадров {len(starts)}: нужно хотя бы 6 (ядро {FRAME_START} отмечает начало кадра)")
    first, last = 2 * len(starts) // 3, len(starts) - 1
    return first, last, starts[first], starts[last], starts


def frame_numbers(db):
    """Числа кадра: время, занятость карты, обмены и вызовы процессора, время по ядрам — всё на кадр."""
    kernels = db.execute(KERNELS).fetchall()
    first, last, begin, end, starts = window_of(kernels)
    frames, inside = last - first, lambda t: begin <= t < end
    per = defaultdict(lambda: {"ns": [], "threads": []})
    for start, stop, name, threads in kernels:
        if inside(start):
            per[name]["ns"].append(stop - start), per[name]["threads"].append(threads)
    copies = {kind: [(stop - start, size, call or 0) for start, stop, size, k, call in db.execute(COPIES) if k == kind and inside(start)]
              for kind in (TO_DEVICE, TO_HOST)}
    calls = defaultdict(list)
    for name, start, ns in db.execute(CALLS):
        if inside(start):
            calls[name].append(ns)
    busy = sum(sum(k["ns"]) for k in per.values()) + sum(c[0] for kind in copies.values() for c in kind)
    return {"first": first, "last": last, "frames": frames, "frame_ms": (end - begin) / frames / 1e6, "busy_ms": busy / frames / 1e6,
            "kernels": {name: {"ms": sum(k["ns"]) / frames / 1e6, "launches": len(k["ns"]) / frames, "median_us": statistics.median(k["ns"]) / 1e3,
                               "threads": statistics.median(k["threads"])} for name, k in per.items()},
            "copies": {name: {"count": len(rows) / frames, "bytes": sum(r[1] for r in rows) / frames, "device_ms": sum(r[0] for r in rows) / frames / 1e6,
                              "call_ms": sum(r[2] for r in rows) / frames / 1e6} for name, rows in (("to_device", copies[TO_DEVICE]), ("to_host", copies[TO_HOST]))},
            "calls": {name: {"count": len(ns) / frames, "ms": sum(ns) / frames / 1e6} for name, ns in calls.items()},
            "idle": idle(db, begin, end, frames, starts),
            "middle": starts[(first + last) // 2], "next": starts[(first + last) // 2 + 1]}


def idle(db, begin, end, frames, starts):
    """Простой карты за кадр по причинам, мс: после чтения процессором (карта ждёт, пока он решит, что запускать), между
    запусками (карта выполнила ядро раньше, чем процессор поставил следующее), между кадрами."""
    work = [(start, stop, "kernel") for start, stop, _, _ in db.execute(KERNELS)]
    work += [(start, stop, "read" if kind == TO_HOST else "write") for start, stop, _, kind, _ in db.execute(COPIES)]
    work = sorted(w for w in work if begin <= w[0] < end)
    borders, total = set(starts), {"после чтения процессором": 0, "между запусками": 0, "между кадрами": 0}
    for (_, stop, kind), (start, _, _) in zip(work, work[1:]):
        if start > stop:
            total["между кадрами" if start in borders else "после чтения процессором" if kind == "read" else "между запусками"] += start - stop
    return {name: ns / frames / 1e6 for name, ns in total.items()}


def copy_cost(db):
    """Цена обмена по размеру за весь прогон: число, время на карте (медиана), наименьшее время вызова, скорость больших."""
    rows = []
    for limit, label in ((1 << 10, "до 1 КБ"), (1 << 16, "до 64 КБ"), (1 << 20, "до 1 МБ"), (1 << 62, "больше 1 МБ")):
        for kind, name in ((TO_DEVICE, "ЦП → карта"), (TO_HOST, "карта → ЦП")):
            group = [(stop - start, size, call) for start, stop, size, k, call in db.execute(COPIES) if k == kind and limit / 64 < size <= limit and call]
            if group:
                size, ns = sum(g[1] for g in group), sum(g[0] for g in group)
                rows.append({"size": label, "way": name, "count": len(group), "device_us": statistics.median(g[0] for g in group) / 1e3,
                             "call_us": min(g[2] for g in group) / 1e3, "gb_s": size / ns if size > (1 << 20) else None})
    return rows


def longest(db, name, begin, end):
    """Сколько запусков ядра name пропустить, чтобы попасть на самый долгий его запуск в кадре [begin, end)."""
    launches = [(start, stop - start) for start, stop, kernel, _ in db.execute(KERNELS) if kernel == name]
    inside = [k for k, (start, _) in enumerate(launches) if begin <= start < end]
    return max(inside, key=lambda k: launches[k][1]) if inside else None


def counters(ncu, command, out, name, skip):
    """Аппаратные счётчики одного запуска ядра (Nsight Compute); читаются модулем ncu_report из его установки."""
    report = out / f"{name}.ncu-rep"
    subprocess.run([ncu, "--kernel-name", name, "--launch-skip", str(skip), "--launch-count", "1", "--set", "full", "--force-overwrite", "-o", str(out / name),
                    *command], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, check=True)
    module = next(p / "extras" / "python" for p in Path(ncu).resolve().parents if (p / "extras" / "python" / "ncu_report.py").exists())
    sys.path.insert(0, str(module))
    import ncu_report
    action = ncu_report.load_report(str(report)).range_by_idx(0).action_by_idx(0)
    value = lambda metric: action.metric_by_name(metric).value() if metric in action.metric_names() else 0
    stalls = {reason: value(f"smsp__average_warps_issue_stalled_{reason}_per_issue_active.ratio") for reason in STALLS}
    warps = value("launch__thread_count") / 32
    limits = {"регистры": value("launch__occupancy_limit_registers"), "общая память": value("launch__occupancy_limit_shared_mem"),
              "варпы": value("launch__occupancy_limit_warps"), "блоки": value("launch__occupancy_limit_blocks")}
    return {"ms": value("gpu__time_duration.sum") / 1e6, "threads": value("launch__thread_count"), "registers": value("launch__registers_per_thread"),
            "warps": value("sm__warps_active.avg.per_cycle_active"), "warps_max": value("device__attribute_max_warps_per_multiprocessor"),
            "processors": value("device__attribute_multiprocessor_count"),
            "limit": min(limits, key=limits.get), "issue": 100 * value("smsp__issue_active.avg.per_cycle_active"),
            "lanes": value("smsp__thread_inst_executed_per_inst_executed.ratio"), "l1": value("l1tex__throughput.avg.pct_of_peak_sustained_elapsed"),
            "l2": value("lts__throughput.avg.pct_of_peak_sustained_elapsed"), "dram_gb_s": value("dram__bytes.sum.per_second") / 1e9,
            "loads": (value("l1tex__t_requests_pipe_lsu_mem_global_op_ld.sum") + value("l1tex__t_requests_pipe_lsu_mem_local_op_ld.sum")) / warps,
            "stores": (value("l1tex__t_requests_pipe_lsu_mem_global_op_st.sum") + value("l1tex__t_requests_pipe_lsu_mem_local_op_st.sum")) / warps,
            "stack": (value("l1tex__t_requests_pipe_lsu_mem_local_op_ld.sum") + value("l1tex__t_requests_pipe_lsu_mem_local_op_st.sum")) / warps,
            "instructions": value("smsp__inst_executed.sum") / warps, "stalls": {k: v for k, v in stalls.items() if v >= 0.5}}


LOAD = "smsp__inst_executed.sum,smsp__thread_inst_executed_per_inst_executed.ratio,dram__bytes_read.sum,dram__bytes_write.sum"


def load(ncu, command, out, db, numbers):
    """Загрузка карты вычислениями за средний кадр: выполненные команды нитей против того, что карта могла бы выполнить за
    время кадра (мультипроцессоры × команд за такт × 32 нити × частота), и поток памяти против пропускной способности шины."""
    starts = [start for start, _, _, _ in db.execute(KERNELS)]
    skip, count = sum(t < numbers["middle"] for t in starts), sum(numbers["middle"] <= t < numbers["next"] for t in starts)
    subprocess.run([ncu, "--launch-skip", str(skip), "--launch-count", str(count), "--metrics", LOAD, "--force-overwrite", "-o", str(out / "load"), *command],
                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, check=True)
    module = next(p / "extras" / "python" for p in Path(ncu).resolve().parents if (p / "extras" / "python" / "ncu_report.py").exists())
    sys.path.insert(0, str(module))
    import ncu_report
    launches = ncu_report.load_report(str(out / "load.ncu-rep")).range_by_idx(0)
    warps = threads = memory = 0
    for k in range(launches.num_actions()):
        action = launches.action_by_idx(k)
        value = lambda metric: action.metric_by_name(metric).value() or 0
        warps += value("smsp__inst_executed.sum")
        threads += value("smsp__inst_executed.sum") * value("smsp__thread_inst_executed_per_inst_executed.ratio")
        memory += value("dram__bytes_read.sum") + value("dram__bytes_write.sum")
    device = lambda name: launches.action_by_idx(0).metric_by_name(f"device__attribute_{name}").value()
    slots = device("multiprocessor_count") * device("max_ipc_per_multiprocessor") * device("clock_rate") * 1e3  # команд варпов в секунду
    bus = device("fb_bus_width") * 2 * device("max_mem_frequency_khz") * 1e3 / 8                                  # байт в секунду
    frame, busy = numbers["frame_ms"] / 1e3, numbers["busy_ms"] / 1e3
    return {"launches": count, "time": 100 * busy / frame, "commands": 100 * threads / (32 * slots * frame), "issue": 100 * warps / (slots * busy),
            "lanes": threads / warps, "memory": 100 * memory / (bus * frame), "memory_mb": memory / 1e6, "bus_gb_s": bus / 1e9}


def verdict(c):
    """Во что упирается ядро: все сработавшие правила; пороги — доли предела карты."""
    found, memory = [], c["loads"] + c["stores"]
    if c["l1"] >= 70:
        found.append(f"обращения к памяти: блок загрузки занят на {c['l1']:.0f} %")
    if memory and c["stack"] >= memory / 2:
        found.append(f"стек нити лежит в памяти карты: к нему {100 * c['stack'] / memory:.0f} % обращений")
    if c["lanes"] < 12:
        found.append(f"в варпе работают {c['lanes']:.1f} нити из 32: цепочка в одной нити или расхождение веток")
    if c["warps"] < c["warps_max"] / 4 and c["limit"] != "варпы" and c["threads"] / 32 > c["warps_max"] * c["processors"]:
        found.append(f"мало варпов на мультипроцессоре ({c['warps']:.0f} из {c['warps_max']:.0f}): предел — {c['limit']}")
    return "; ".join(found) or "счёт и задержки команд: память и ширина варпа не при чём"


def reference_ms(command):
    """Время на кадр программы сравнения: число перед «мс на кадр» или поле frame_ms в её выводе."""
    text = subprocess.run(command, shell=True, capture_output=True, text=True, encoding="utf-8", errors="replace").stdout
    found = re.findall(r"([\d.]+)\s*мс на кадр", text) or re.findall(r'"frame_ms":([\d.]+)', text)
    return float(found[-1]) if found else None


def print_frame(numbers, command):
    n, copies, calls = numbers, numbers["copies"], numbers["calls"]
    launch, wait = calls.get("cuLaunchKernel", {"count": 0, "ms": 0}), calls.get("cuCtxSynchronize", {"ms": 0})
    print(f"Кадр карты: {' '.join(command)} — кадры {n['first']}–{n['last'] - 1}")
    print(f"  время кадра {n['frame_ms']:.2f} мс, карта занята {n['busy_ms']:.2f} мс ({100 * n['busy_ms'] / n['frame_ms']:.0f} %)")
    print("Обмены ЦП ↔ карта за кадр")
    for key, title in (("to_device", "запись ЦП → карта"), ("to_host", "чтение карта → ЦП")):
        c = copies[key]
        print(f"  {title}: {c['count']:.0f} раз, {c['bytes'] / 1024:.1f} КБ, на карте {c['device_ms']:.3f} мс, вызовы на процессоре {c['call_ms']:.2f} мс")
    print(f"  запусков ядер {launch['count']:.0f}, постановка в очередь {launch['ms']:.2f} мс; ожидание конца кадра {wait['ms']:.2f} мс")
    print("  простой карты: " + ", ".join(f"{name} {ms:.2f} мс" for name, ms in n["idle"].items()))
    print("Ядра за кадр: мс, доля времени карты, запусков, мкс на запуск (медиана), нитей (медиана)")
    for name, k in sorted(n["kernels"].items(), key=lambda item: -item[1]["ms"])[:12]:
        print(f"  {name:26s} {k['ms']:7.2f} {100 * k['ms'] / n['busy_ms']:5.1f} % {k['launches']:6.0f} {k['median_us']:9.1f} {k['threads']:9.0f}")


def print_counters(name, c):
    stalls = ", ".join(f"{STALLS[k]} {v:.1f}" for k, v in sorted(c["stalls"].items(), key=lambda item: -item[1]))
    print(f"  {name}: {c['ms']:.2f} мс под счётчиками, нитей {c['threads']:.0f}, регистров {c['registers']:.0f}")
    print(f"    упирается в — {verdict(c)}")
    print(f"    варпов на мультипроцессоре {c['warps']:.1f} из {c['warps_max']:.0f} (предел — {c['limit']}), выдача команд {c['issue']:.0f} %, нитей на команду "
          f"{c['lanes']:.1f} из 32")
    print(f"    блок загрузки {c['l1']:.0f} %, кэш L2 {c['l2']:.0f} %, память карты {c['dram_gb_s']:.1f} ГБ/с; на варп: команд {c['instructions']:.0f}, "
          f"чтений {c['loads']:.0f}, записей {c['stores']:.0f} (из них стек нити {c['stack']:.0f})")
    print(f"    ждущих варпов на выданную команду: {stalls}")


def main():
    sys.stdout.reconfigure(encoding="utf-8")
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--top", type=int, default=3), parser.add_argument("--reference"), parser.add_argument("--out", default="build/gpu-profile")
    parser.add_argument("--load", action="store_true")
    parser.add_argument("command", nargs="+")
    args = parser.parse_args()
    nsys, ncu, out = tool("nsys", "KP_NSYS"), tool("ncu", "KP_NCU"), Path(args.out)
    if not nsys:
        raise SystemExit("нет nsys (Nsight Systems): задайте KP_NSYS")
    out.mkdir(parents=True, exist_ok=True)
    db = trace(nsys, args.command, out)
    numbers = frame_numbers(db)
    print_frame(numbers, args.command)
    numbers["copy_cost"] = copy_cost(db)
    print("Цена обмена по размеру (весь прогон): раз, на карте (медиана), вызов на процессоре (наименьший), скорость")
    for row in numbers["copy_cost"]:
        speed = f", {row['gb_s']:.1f} ГБ/с" if row["gb_s"] else ""
        print(f"  {row['size']:12s} {row['way']}: {row['count']:5d} раз, {row['device_us']:8.1f} мкс, {row['call_us']:8.1f} мкс{speed}")
    numbers["counters"] = {}
    if ncu and args.top > 0:
        print("Во что упирается ядро (Nsight Compute, самый долгий запуск среднего кадра)")
        for name in sorted(numbers["kernels"], key=lambda k: -numbers["kernels"][k]["ms"])[:args.top]:
            numbers["counters"][name] = counters(ncu, args.command, out, name, longest(db, name, numbers["middle"], numbers["next"]))
            print_counters(name, numbers["counters"][name])
    if ncu and args.load:
        numbers["load"] = m = load(ncu, args.command, out, db, numbers)
        print(f"Загрузка карты за кадр ({m['launches']} запусков)")
        print(f"  по времени: карта занята {m['time']:.0f} % кадра — это показывает nvidia-smi")
        print(f"  по вычислениям: выполнено {m['commands']:.1f} % команд, которые карта могла бы выполнить за кадр")
        print(f"    пока занята: выдаёт команду в {m['issue']:.0f} % тактов, в команде работают {m['lanes']:.1f} нити варпа из 32")
        print(f"  по памяти: {m['memory_mb']:.0f} МБ за кадр — {m['memory']:.0f} % пропускной способности шины ({m['bus_gb_s']:.0f} ГБ/с)")
    if args.reference:
        numbers["reference_ms"] = reference_ms(args.reference)
        if numbers["reference_ms"]:
            print(f"Сравнение: {args.reference} — {numbers['reference_ms']:.2f} мс на кадр; карта — {numbers['frame_ms']:.2f} мс "
                  f"(отношение {numbers['reference_ms'] / numbers['frame_ms']:.2f})")
    print(json.dumps({"tool": "gpu_profile", "command": " ".join(args.command), "scene": os.environ.get("KP_SCENE", ""), **numbers}, ensure_ascii=False))


if __name__ == "__main__":
    main()
