"""Счётчик исполненных полос и выборка истинного RIP внутри relax. Работает с отдельным диагностическим прогоном."""
import argparse
from collections import Counter
import csv
import hashlib
import json
import math
from pathlib import Path, PureWindowsPath
import re
from statistics import mean, stdev
import struct
import subprocess
import tarfile


SAMPLER = "9d0a3c69384473b92c9d8b62575192c7e4bcfd46ee35190ce324cac173e787b4"
KERNEL = "3e999c354e85ced38dbbb23817114f9ab99330c876dc0567be1e7ff64fea6852"
NATIVE_WIDE = "3b8481229692249d534cfe7a04c4525f1f9c8537c90d2fdeaeb53e276bd9b549"
NATIVE_SCALAR = "17c5b03d244799de76fd5d0ba863c7a612d859ac38d2ed9436ec88343d7f6e9c"
MARK = "V KPSOLVER-RIP1"
FRAMES = 600
ARGUMENTS = {"ours": ["realtime", "32", "--box3d"], "box": ["32", "240", "480"]}
FIELDS = ("frame packets wide_patches wide_rows scalar_patches scalar_rows dummy_patches dummy_rows "
          "short_rows vector_iterations overflow_patches overflow_wide zero_warm_rows zero_point_patches").split()


def sha(path):
    value = hashlib.sha256()
    with path.open("rb") as file:
        for chunk in iter(lambda: file.read(65536), b""):
            value.update(chunk)
    return value.hexdigest()


def parent_files(args):
    done = json.loads((args.directory / "done.txt").read_text(encoding="utf-8-sig"))
    equal(done["status"], "DONE", "parent completion")
    digest = sha(args.archive)
    equal(digest, done["archive_sha"].lower(), "parent archive SHA-256")
    wanted = {"images.json"}
    for scene in ("heap-64", "heapb-64"):
        for author in ARGUMENTS:
            wanted.update((f"capture-{scene}-{author}.json", f"{scene}-{author}.kpstate"))
            for engine in ARGUMENTS:
                for circle in range(1, 6):
                    wanted.add(f"{circle}-{scene}-{author}-{engine}.json")
    seen = set()
    with tarfile.open(args.archive, "r|gz") as copied:
        for member in copied:
            name = member.name.removeprefix("./")
            if name not in wanted:
                continue
            if not member.isfile() or name in seen:
                raise ValueError(f"duplicate or non-file parent record: {name}")
            seen.add(name)
            hashed = hashlib.sha256(copied.extractfile(member).read()).hexdigest()
            equal(hashed, sha(args.directory / name), f"frozen parent file {name}")
    equal(wanted - seen, set(), "missing parent files")
    return dict(parent_sha256=digest, checked_files=len(wanted))


def equal(actual, expected, what):
    if actual != expected:
        raise ValueError(f"{what}: {actual!r} != {expected!r}")


def single(source, old, new):
    equal(source.count(old), 1, f"source anchor {old}")
    return source.replace(old, new)


def sampler_source(args):
    # StackWalk64 возвращает раскрученный стек. Первый элемент буфера теперь всегда регистр RIP.
    equal(sha(args.source), SAMPLER, "sampler.cpp SHA-256")
    src = args.source.read_text(encoding="utf-8")
    marker = "if (!GetThreadContext(thread, &context)) return stack;"
    src = single(src, marker, marker + "\n    stack.push_back(context.Rip);")
    marker = "stack.push_back(frame.AddrPC.Offset);"
    src = single(src, marker, "if (depth || frame.AddrPC.Offset != context.Rip) " + marker)
    marker = "if (!out) return 4;"
    src = single(src, marker, marker + '\n    std::fputs("' + MARK + '\\n", out);')
    marker = "startup.cb = sizeof startup;"
    src = single(src, marker, marker + """
    startup.dwFlags = STARTF_USESTDHANDLES;
    startup.hStdInput = GetStdHandle(STD_INPUT_HANDLE);
    startup.hStdOutput = GetStdHandle(STD_OUTPUT_HANDLE);
    startup.hStdError = GetStdHandle(STD_ERROR_HANDLE);""")
    marker = "    return 0;\n}"
    src = single(src, marker, "    return static_cast<int>(code);\n}")
    with args.destination.open("x", encoding="utf-8", newline="\n") as out:
        out.write(src)


def trace_sha(path):
    digest = hashlib.sha256()
    count = 0
    for row in path.read_bytes().splitlines():
        if not row.startswith(b'{"frame":'):
            continue
        equal(json.loads(row)["frame"], count, f"trace order in {path}")
        count += 1
        digest.update(row + b"\n")
    equal(count, FRAMES, f"trace length in {path}")
    return digest.hexdigest()


def receipt(log, state_sha, engine):
    meta = json.loads(log.with_suffix(".json").read_text(encoding="utf-8-sig"))
    equal(meta["pose_sha"].lower(), state_sha, "replay state SHA-256")
    equal(meta["sha256"]["log"].lower(), sha(log), "trace file SHA-256")
    for key, expected in dict(program=engine, arguments=ARGUMENTS[engine], frames=FRAMES, threads=1, mask=8192, exit=0).items():
        equal(meta[key], expected, f"run receipt {key}")
    if meta["round"] < 1 or meta["source"] not in ARGUMENTS:
        raise ValueError("positive replay round and known state author required")
    for which in ("first", "second"):
        sample = meta["loads"][which]
        if {k for k in sample} != {"12", "13"} or any(not 0 <= v <= 25 for v in sample.values()):
            raise ValueError(f"core load out of bounds in {log}")
    return meta


def inputs(args):
    with args.states.open("rb") as state:
        magic, bodies, frames = struct.unpack("<8sII", state.read(16))
        equal((magic, frames), (b"KPSTATE1", FRAMES), "state header")
        if not bodies:
            raise ValueError("no bodies")
        equal(args.states.stat().st_size, 16 + FRAMES * (4 + 52 * bodies), "state size")
        for frame in range(FRAMES):
            equal(state.read(4), struct.pack("<I", frame), "state order")
            state.seek(52 * bodies, 1)
    state_sha = sha(args.states)
    seen = receipt(args.observed, state_sha, args.engine)
    control = receipt(args.control, state_sha, args.engine)
    for field in ("scene", "scene_sha", "source", "round"):
        equal(seen[field], control[field], f"same replay {field}")
    readback = control["sha256"]["readback"].lower()
    equal(seen["sha256"]["readback"].lower(), readback, "identical restored state, every body and frame")
    recorded = trace_sha(args.observed)
    equal(recorded, trace_sha(args.control), "same-engine trace")
    witness = dict(scene=seen["scene"], engine=args.engine, source=seen["source"], round=seen["round"],
                   states_sha256=state_sha, readback_sha256=readback, trace_sha256=recorded)
    return seen, control, witness


def packing(args):
    seen, clean, result = inputs(args)
    equal(seen["sha256"]["solver_packing"].lower(), sha(args.packets), "observer counters SHA-256")
    field = "packing" if args.engine == "ours" else "stages"
    equal(clean["sha256"][field].lower(), sha(args.reference), "independent counts SHA-256")
    with args.packets.open(encoding="utf-8-sig", newline="") as a, args.reference.open(encoding="utf-8-sig", newline="") as b:
        packets = csv.DictReader(a)
        equal(packets.fieldnames, FIELDS, "counter schema")
        rows, official = list(packets), list(csv.DictReader(b))
    equal((len(rows), len(official)), (FRAMES, FRAMES), "frame count")
    totals, late = Counter(), Counter()
    for i, (row, check) in enumerate(zip(rows, official)):
        c = {k: int(v) for k, v in row.items()}
        if min(c.values()) < 0:
            raise ValueError(f"negative count at {i}")
        equal((c.pop("frame"), int(check["frame"])), (i, i), "frame order")
        equal(c["wide_patches"] + c["dummy_patches"], c["packets"] * 8, "contact lanes")
        equal(c["wide_rows"] + c["short_rows"] + c["dummy_rows"], c["vector_iterations"] * 8, "point lanes")
        equal(c["wide_rows"] + c["scalar_rows"], int(check["rows"]), "independent count of points")
        if args.engine == "ours":
            equal((c["wide_patches"], c["scalar_patches"]), (int(check["wide_patches"]), int(check["scalar_patches"])), "K backend")
            equal(c["dummy_patches"], 0, "K complete W8 only")
        else:
            equal(c["wide_patches"] + c["scalar_patches"], int(check["manifolds"]), "native touching contact count")
            equal((c["overflow_wide"], c["overflow_patches"]), (0, c["scalar_patches"]), "native overflow")
        totals.update(c)
        if i >= 300:
            late.update(c)
    return dict(result, frames_0_599=totals, frames_300_599=late, packets_sha256=sha(args.packets))


def sample_file(path, module):
    modules, samples = [], []
    with path.open(encoding="utf-8", errors="replace") as source:
        equal(source.readline().strip(), MARK, "true RIP capture format")
        for row in source:
            parts = row.split()
            if not parts:
                continue
            if parts[0] == "M" and PureWindowsPath(" ".join(parts[4:])).name.casefold() == module.casefold():
                modules.append(tuple(int(p, 16) for p in parts[1:4]))
            if parts[0] == "S":
                if len(parts) < 3:
                    raise ValueError("empty sample stack")
                samples.append((int(parts[1]), [int(x, 16) for x in parts[2:]]))
    equal(len(modules), 1, "loaded executable identity")
    start, size, image = modules[0]
    # Первый адрес — RIP; следующие адреса указывают на инструкцию после call.
    return [(tid, [pc - start + image - (i > 0) if start <= pc < start + size else None
                   for i, pc in enumerate(stack)]) for tid, stack in samples]


def symbol_frames(exe, samples, symbolizer):
    addresses = sorted({address for _, stack in samples for address in stack if address is not None})
    if not addresses:
        raise ValueError("no addresses from executable")
    options = [symbolizer, "--obj=" + str(exe), "--output-style=JSON", "--inlining", "--demangle", "--functions=linkage"]
    proc = subprocess.run(options, input="".join(f"{x:#x}\n" for x in addresses), capture_output=True, text=True, check=True)
    records = [json.loads(line) for line in proc.stdout.splitlines()]
    equal(len(records), len(addresses), "symbolized addresses")
    result = {None: []}
    for addr, record in zip(addresses, records):
        equal(int(record["Address"], 16), addr, "symbolizer order")
        result[addr] = [(PureWindowsPath(f.get("FileName", "")).name, f.get("Line", 0), f.get("FunctionName", ""))
                        for f in record.get("Symbol", [])]
    return result


def is_relax(chain, engine):
    if engine == "box":
        return any("b3SolveContacts" in name or (src == "contact_solver_wide.inl" and 1197 <= line <= 1382)
                   or (src == "contact_solver.c" and 501 <= line <= 688) for src, line, name in chain)
    for src, line, name in chain:
        if src == "ContactKernel.h" and (67 <= line <= 92 or 99 <= line <= 102):
            return True
        if src == "Frame.cpp" and line == 69:
            return True
        if "kp::boxstep::" in name and ("::normals<false," in name or "::solve<false," in name
                                         or re.search(r"(?:Pass::relax|\(kp::boxstep::Pass\)2)\s*>", name)):
            return True
    return False


# Только строки физического тела операции. Совместная запись скоростей, gather/scatter и распределение остаются отдельными.
RANGES = {
    "ContactKernel.h": [(40, 59, "normal"), (61, 61, "normal_load_and_lever"), (67, 73, "rolling"),
                        (76, 80, "twist"), (83, 91, "tangent")],
    "contact_solver_wide.inl": [(1223, 1225, "normal"), (1228, 1228, "normal"), (1229, 1230, "tangent"),
                                (1237, 1262, "normal"), (1263, 1264, "normal_load_and_lever"), (1266, 1269, "normal"),
                                (1274, 1303, "rolling"), (1308, 1316, "twist"), (1321, 1368, "tangent")],
    "contact_solver.c": [(554, 582, "normal"), (583, 584, "normal_load_and_lever"), (587, 592, "normal"),
                         (597, 605, "twist"), (609, 625, "rolling"), (630, 672, "tangent")],
}


def classify(stack, frames, engine):
    chain = [f for address in stack for f in frames[address]]
    if not is_relax(chain, engine):
        return "outside_or_unresolved"
    allowed = {"ContactKernel.h"} if engine == "ours" else {"contact_solver_wide.inl", "contact_solver.c"}
    # Лишь инструкции верхнего физического кадра получают метку механизма. Стек нужен для поиска контекста relax.
    for src, line, _ in frames[stack[0]]:
        if src not in allowed:
            continue
        for low, high, name in RANGES[src]:
            if low <= line <= high:
                return name
    return "shared_or_unmapped_relax"


def backend(stack, frames, engine):
    names = [name for pc in stack for _, _, name in frames[pc]]
    if engine == "box":
        if any("b3SolveContacts_ConvexW8" in name for name in names):
            return "w8"
        if any(name == "b3SolveContacts_Mesh" or name == "b3SolveContacts_Overflow" for name in names):
            return "overflow"
    else:
        if any("::scalarKernel<" in name or "::scalarPass(" in name for name in names):
            return "scalar"
        if any("::Packet::solve<" in name for name in names):
            return "w8"
    return "backend_unresolved"


def relax_ms(path, meta, engine):
    equal(sha(path), meta["sha256"]["stages"].lower(), "control stages SHA-256")
    with path.open(encoding="utf-8-sig") as inp:
        if engine == "ours":
            values = []
            for line in inp:
                row = line.split()
                equal(len(row), 14, "K diagnostic stage columns")
                values.append(float(row[10]))
        else:
            data = list(csv.DictReader(inp))
            equal([int(row["frame"]) for row in data], list(range(FRAMES)), "native stage sequence")
            values = [float(row["relax"]) for row in data]
    equal(len(values), FRAMES, "relax stage count")
    if not all(math.isfinite(v) and v >= 0 for v in values):
        raise ValueError("invalid clean relax times")
    return mean(values)


def sampled(args):
    seen, clean, witness = inputs(args)
    exe_sha = sha(args.exe)
    equal(exe_sha, seen["exe_sha"].lower(), "profiled executable SHA-256")
    equal(sha(args.samples), seen["sha256"]["solver_samples"].lower(), "samples SHA-256")
    expected = {"ContactKernel.h": KERNEL} if args.engine == "ours" else {
        "contact_solver_wide.inl": NATIVE_WIDE, "contact_solver.c": NATIVE_SCALAR}
    for file, expected_sha in expected.items():
        equal(sha(args.sources / file), expected_sha, f"pinned line map for {file}")
    samples = sample_file(args.samples, args.module or args.exe.name)
    frames = symbol_frames(args.exe, samples, args.symbolizer)
    totals, threads, details = Counter(), Counter(), Counter()
    for tid, stack in samples:
        role = classify(stack, frames, args.engine)
        totals[role] += 1
        if role != "outside_or_unresolved":
            threads[tid] += 1
            details[backend(stack, frames, args.engine) + "." + role] += 1
    if len(threads) > 1:
        raise ValueError(f"expected one solver thread, got {threads}")
    return dict(witness, samples_sha256=sha(args.samples), exe_sha256=exe_sha, counts=totals,
                counts_by_backend=details, relax_samples=sum(threads.values()), solver_thread=next(iter(threads), None),
                mapped=bool(totals["normal"] and totals["tangent"]), clean_relax_ms=relax_ms(args.control.with_suffix(".stages"), clean, args.engine))


def interval5(observations):
    equal(len(observations), 5, "paired rounds")
    centre = mean(observations)
    delta = 2.776 * stdev(observations) / math.sqrt(5)
    return dict(mean=centre, lower=centre-delta, upper=centre+delta)


def sample_summary(rows):
    result = {"relax_rip_per_round": [r["relax_samples"] for r in rows],
              "outside_or_unresolved_per_round": [r["counts"].get("outside_or_unresolved", 0) for r in rows]}
    if not all(r["mapped"] for r in rows):
        return dict(result, status="INCONCLUSIVE")
    for label, sought in (("normal", ("normal",)), ("friction", ("rolling", "twist", "tangent")),
                          ("shared_or_unmapped", ("shared_or_unmapped_relax",)),
                          ("load_and_lever", ("normal_load_and_lever",))):
        fraction = [sum(r["counts"].get(tag, 0) for tag in sought) / r["relax_samples"] for r in rows]
        # Это время, условно распределённое по выборке; исходный секундомер измерял весь relax.
        result[label] = dict(rip_fraction=interval5(fraction),
                             conditional_ms_per_frame=interval5([f*r["clean_relax_ms"] for f, r in zip(fraction, rows)]))
    return dict(result, status="SAMPLED")


def run_summary(args):
    groups, comparisons = {}, {}
    for scene in ("heap-64", "heapb-64"):
        for author in ARGUMENTS:
            for engine in ARGUMENTS:
                label = f"{scene}/{author}/{engine}"
                rows = []
                for circle in range(1, 6):
                    path = args.directory / f"{circle}-{scene}-{author}-{engine}.result"
                    info = json.loads(path.read_text(encoding="utf-8"))
                    equal((info["scene"], info["source"], info["engine"], info["round"]), (scene, author, engine, circle), "round identity")
                    rows.append(info)
                for field in ("states_sha256", "trace_sha256", "readback_sha256"):
                    equal(len({r[field] for r in rows}), 1, f"repeated {field}")
                state = rows[0]["states_sha256"]
                equal(comparisons.setdefault(f"{scene}/{author}", state), state, "pair of engines on same state file")
                if args.mode == "Packing":
                    data = {window: rows[0][window] for window in ("frames_0_599", "frames_300_599")}
                    for row in rows[1:]:
                        for window, counts in data.items():
                            equal(row[window], counts, "repeated counts")
                    # Равенство сумм допускает перестановку кадров. Требуем также SHA всех 600 сырых строк.
                    equal(len({r["packets_sha256"] for r in rows}), 1, "per-frame counts")
                    groups[label] = dict(data, status="COUNTED")
                else:
                    groups[label] = sample_summary(rows)
    status = "INCONCLUSIVE" if any(group["status"] == "INCONCLUSIVE" for group in groups.values()) else "DONE"
    return dict(status=status, mode=args.mode, input_hashes=comparisons, groups=groups)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    subs = parser.add_subparsers(dest="op", required=True)
    make = subs.add_parser("sampler-source")
    make.add_argument("source", type=Path)
    make.add_argument("destination", type=Path)
    parent = subs.add_parser("parent")
    parent.add_argument("directory", type=Path)
    parent.add_argument("archive", type=Path)
    summary = subs.add_parser("summary")
    summary.add_argument("mode", choices=("Packing", "Sampled"))
    summary.add_argument("directory", type=Path)
    p = subs.add_parser("packing")
    p.add_argument("packets", type=Path)
    p.add_argument("reference", type=Path, help="KP_ATOM_PACKING (K) or B3_FRAMES_OUT (Box3D)")
    s = subs.add_parser("sampled")
    s.add_argument("samples", type=Path)
    s.add_argument("exe", type=Path)
    s.add_argument("sources", type=Path)
    s.add_argument("--module", help="original loaded EXE basename if the local copy was renamed")
    s.add_argument("--symbolizer", default="llvm-symbolizer")
    for command in (p, s):
        command.add_argument("engine", choices=("ours", "box"))
        command.add_argument("states", type=Path)
        command.add_argument("observed", type=Path, help="trace from this observer run")
        command.add_argument("control", type=Path, help="clean trace, same engine and replay")
    args = parser.parse_args()
    if args.op == "sampler-source":
        sampler_source(args)
    else:
        result = {"packing": packing, "sampled": sampled, "summary": run_summary, "parent": parent_files}[args.op](args)
        print(json.dumps(result, indent=2, sort_keys=True))


if __name__ == "__main__":
    main()
