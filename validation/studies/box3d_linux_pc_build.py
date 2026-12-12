"""Сборка диагностических сравнителей с выборкой RIP. Исходные библиотеки используются только для чтения."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import shlex
import shutil
import subprocess

from box3d_atom_source import one
from box3d_linux_live_search import flags_for


SAMPLER = {"PcSamples.h":"abdbbfd1a2fb946ac02eaf4a3b3ac5a0be0ac994005d24d3482671a0380f1f83",
           "PcSamples.cpp":"3281558bc30a863939cad19b793dbd00b81108733347173f45aff652f264033f"}


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def output(command, **kwargs):
    return subprocess.check_output([str(x) for x in command],env={**os.environ,"LC_ALL":"C"}, **kwargs)


def run(command, **kwargs):
    subprocess.run([str(x) for x in command],env={**os.environ,"LC_ALL":"C"}, check=True, **kwargs)


def debug_command(obj, cmake, new_obj):
    # make -n печатает настоящую команду CMake вместе с особыми флагами Wide.cpp. Получаем её без запуска компиляции.
    build = cmake.parent.parent.parent
    target = str(obj.relative_to(build))
    makefile = str((cmake/"build.make").relative_to(build))
    plan = output(["make","-n","-B","-f",makefile,target], cwd=build, text=True)
    lines = []
    for line in plan.splitlines():
        if " -c " in line and " -o " in line:
            tokens = shlex.split(line)
            if Path(tokens[tokens.index("-o")+1]).name == obj.name:
                lines.append(line)
    if len(lines) != 1:
        raise ValueError(f"cannot identify build recipe for {target}: {lines}")
    words = shlex.split(lines[0])
    cwd = build
    if words[:1] == ["cd"] and words[2] == "&&":
        cwd, words = Path(words[1]), words[3:]
    flags = []
    pos = 0
    while pos < len(words):
        word = words[pos]
        if word in ("-MT","-MF"):
            pos += 2
            continue
        if word == "-o":
            flags.extend(("-o", str(new_obj)))
            pos += 2
            continue
        if word not in ("-MD","-MMD"):
            flags.append(word)
        pos += 1
    return [*flags, "-g"], cwd


def instructions(obj):
    source = output(["objdump","-drw",obj])
    _, first, listing = source.partition(b"Disassembly of section ")
    if not first:
        raise ValueError(f"no disassembly for executable sections in {obj}")
    return first+listing


def with_symbols(lib, target, names, out):
    cmake = lib.parent/"CMakeFiles"/(target+".dir")
    dest = out/lib.name
    shutil.copyfile(lib,dest)
    members = output(["ar","t",lib], text=True).splitlines()
    audits = []
    for name in names:
        found = list(cmake.rglob(name+".o"))
        if len(found)!=1 or members.count(name+".o") != 1:
            raise ValueError(f"missing or ambiguous archive member {name}")
        obj = found[0]
        new_obj = out/obj.name
        command, cwd = debug_command(obj, cmake, new_obj)
        run(command, cwd=cwd)
        original = output(["ar","p",lib,obj.name])
        if hashlib.sha256(original).hexdigest()!=sha(obj):
            raise ValueError(f"archive member differs from actual build object: {obj}")
        old, new = map(instructions,(obj,new_obj))
        same = old == new
        if same:
            run(["ar","r",dest,new_obj])
        audits.append(dict(member=obj.name, text_and_relocations_equal=same, commands=command,
                           original_sha256=sha(obj), debug_sha256=sha(new_obj),
                           original_disassembly=hashlib.sha256(old).hexdigest(), debug_disassembly=hashlib.sha256(new).hexdigest()))
    return dest, audits


def gated(path, dest):
    text = one(path.read_text(), '#include "Atom', '#include "box3d_linux_pc_gate.h"\n#include "Atom')
    mark = '        play([&](double dt) {'
    text = one(text, mark, '        pcgate::start(unsigned(std::stoul(std::getenv("FRAMES"))));\n'+mark)
    ours = path.name == "ours.cpp"
    begin = 'stages.last=atoms.ledger.start();' if ours else 'atoms.ledger.start();'
    text = one(text, begin, "pcgate::enter(); "+begin)
    text = one(text, 'atoms.ledger.stop();','pcgate::leave(); atoms.ledger.stop();')
    text = one(text, '        atoms.finish();','        pcgate::finish(); atoms.finish();')
    if ours:
        marker = '        previous = stage;'
        text = one(text,marker,marker+'\n        if (stage==StepStage::Motion) kpPcSetRelax(1);\n'
                   '        if (stage==StepStage::Friction) kpPcSetRelax(0);')
    dest.write_text(text)


def phase_column(path):
    # Обработчик сигнала из исходника комитета остаётся прежним. Фаза добавляется при записи CSV после выключения таймера.
    text = one(path.read_text(),'frame,pc,module,offset\\n','frame,pc,module,offset,relax\\n')
    text = one(text,'storage[i].frame.load(), pc','storage[i].frame.load()/2, pc')
    text = one(text,'PRIxPTR "\\n", pc - owner->bias', 'PRIxPTR ",%d\\n", pc - owner->bias, storage[i].frame.load()&1')
    text = one(text,'std::fputs(",\\n", out)','std::fprintf(out,",,%d\\n",storage[i].frame.load()&1)')
    path.write_text(text)


def build(args):
    out = args.out.resolve()
    out.mkdir(parents=True,exist_ok=True)
    eng = Path("validation/engines").resolve()
    root = Path.cwd()
    for name, expected in SAMPLER.items():
        if sha(args.sampler/name) != expected:
            raise ValueError(f"unrecognized CPU sampler {name}")
        shutil.copyfile(args.sampler/name,out/name)
    phase_column(out/"PcSamples.cpp")
    study = Path("validation/studies").resolve()
    shutil.copyfile(study/"box3d_linux_pc_gate.h",out/"box3d_linux_pc_gate.h")
    run(["g++","-std=c++17","-O3","-DNDEBUG","-c",out/"PcSamples.cpp","-o",out/"PcSamples.o"])
    manifest = dict(sampler=SAMPLER, sampler_phase_csv_sha256=sha(out/"PcSamples.cpp"))
    fields = (("ours",args.kin,"kinetica-physics",("Wide.cpp","Scalar.cpp")),
              ("box",args.box,"box3d",("wide8.c","contact_solver.c")))
    for name, lib, target, sources in fields:
        lib = lib.resolve()
        instrumented, audit = with_symbols(lib,target,sources,out)
        src = out/(name+".cpp")
        gated(args.harness/("box3d.cpp" if name=="box" else "ours.cpp"),src)
        extra = []
        link = []
        if name=="box":
            if "BOX3D_DOUBLE_PRECISION:BOOL=ON" in (lib.parent.parent/"CMakeCache.txt").read_text():
                extra.append("-DBOX3D_DOUBLE_PRECISION")
            wrapper = out/"phase-wrap.o"
            run(["gcc",*flags_for(lib,"box3d","C"),"-I"+str(args.ref.resolve()/"src"),
                 "-I"+str(args.ref.resolve()/"include"),"-c",study/"box3d_linux_pc_wrap.c","-o",wrapper])
            link = [wrapper,*["-Wl,--wrap=b3SolveContacts_"+kind for kind in ("Convex","MeshWide","Overflow")]]
        run(["g++","-std=c++17","-O3","-DNDEBUG","-ffp-contract=off","-DKP_ATOM_PREPARED_COUNTS",*extra,
             "-I"+str(eng),"-I"+str(root/"include"),"-I"+str(root/"src/dynamics/box_step"),
             "-I"+str(args.ref.resolve()/"include"),src,out/"PcSamples.o",*link,instrumented,"-pthread","-ldl","-lrt","-o",out/name])
        manifest[name] = dict(sha256=sha(out/name),baseline_archive=sha(lib),objects=audit)
    (out/"pc-images.json").write_text(json.dumps(manifest,indent=2)+"\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ("harness","kin","box","sampler","out"):
        parser.add_argument(key, type=Path)
    parser.add_argument("--ref", type=Path, default=Path("research/refs/box3d"))
    build(parser.parse_args())
