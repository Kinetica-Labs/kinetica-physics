"""Собрать отдельный измеритель из снимка. Статическая библиотека штатного таймера остаётся исходной."""
import argparse
import json
import re
import subprocess
from pathlib import Path

def replace(text, old, new):
    if text.count(old) != 1:
        raise ValueError(f"Неоднозначная точка измерения {old}")
    return text.replace(old, new)

def scope(text, marker, group, extra=""):
    if text.count(marker) != 1:
        raise ValueError(f"Неоднозначная функция {marker}")
    start = text.index("{", text.index(marker) + len(marker)) + 1
    out = f"\n    tail_probe::Scope measure(tail_probe::{group});" + extra
    return text[:start] + out + text[start:]

def cpp(source, name, scopes=(), edits=()):
    path = source / name
    text = path.read_text(encoding="utf8")
    for marker, group in scopes:
        text = scope(text, marker, group)
    for old, new in edits:
        text = replace(text, old, new)
    path.write_text('#include "TailProbe.h"\n'+text, encoding="utf8")

def geometry(src):
    cpp(src, "src/collision/narrowphase/Gjk.cpp", [("ClosestPoints closestPoints(", "gjk")],
        [("return closestPointsOf(", "const auto gap = closestPointsOf("),
         ("farther);", "farther);\n    tail_probe::add(tail_probe::gjk_iterations, gap.iterations);\n    tail_probe::add(tail_probe::gjk_beyond, gap.beyond); tail_probe::add(tail_probe::gjk_overlap, gap.coresOverlap);\n    return gap;")])
    cpp(src, "src/collision/narrowphase/Sat.cpp", [("SeparatingAxis scanAxes(", "sat"), ("SeparatingAxis findFaceAxis(", "sat")])
    cpp(src, "src/collision/narrowphase/HullVsHullAlgorithm.cpp", [("ContactManifold HullVsHullAlgorithm::clip(", "clip")])
    cpp(src, "src/collision/ContactPair.cpp", [("ContactManifold manifoldOf(", "manifold"), ("bool againstPlane(", "plane")], [
        ("if (distance > reachableAlong(a, b, gap.normal, reach, witnessTime) + kContactDistance) return std::nullopt;",
         "if (distance > reachableAlong(a, b, gap.normal, reach, witnessTime) + kContactDistance) { tail_probe::add(tail_probe::remote_witness); return std::nullopt; }")])
    cpp(src, "src/collision/ManifoldMemory.cpp",
        [(x,"carry") for x in ("std::optional<ManifoldMemory::Entry> ManifoldMemory::entryOf(",
          "const ManifoldMemory::Entry* ManifoldMemory::valid(", "void ManifoldMemory::carryInto(", "void ManifoldMemory::replace(")])
    cpp(src, "src/collision/PairFinder.cpp",
        [("void PairFinder::collect(Real h, std::vector<ContactPair>& pairs)", "search"), ("std::pair<int, int>> PairFinder::candidates(", "broad"),
         ("std::pair<int, int>> partPairs(", "part_bounds"), ("static bool coversDepth(", "carry"),
         ("bool PairFinder::keptApart(", "distance_cache"), ("bool PairFinder::quietHolds(", "distance_cache")],
        [("if (listed(key[0]", "tail_probe::add(tail_probe::part_pairs);\n    if (listed(key[0]"),
         ("const StepArray<std::pair<int, int>> candidates = this->candidates(h, fastest);",
          "const StepArray<std::pair<int, int>> candidates = this->candidates(h, fastest);\n    tail_probe::add(tail_probe::body_pairs, int(candidates.size()));"),
         ("if (found.far) found.far->live", "if (carried) tail_probe::add(tail_probe::transferred);\n    if (found.far) found.far->live"),
         ("found.pairs.push_back({*pair, nullptr, -1});",
          "tail_probe::add(pair->manifold.count ? tail_probe::fresh : tail_probe::empty_pairs);\n        if (pair->manifold.count == 1 && pair->manifold.points[0].id == kSeparatedWitness) tail_probe::add(tail_probe::witnesses);\n        found.pairs.push_back({*pair, nullptr, -1});"),
         ("kept.push_back(entry);", "tail_probe::add(tail_probe::transferred);\n        kept.push_back(entry);")])

def solver(src):
    cpp(src, "src/dynamics/time_stepping/PreparedNormals.cpp",
        [("PreparedNormals::PreparedNormals(", "prepare"), ("void PreparedNormals::solve(", "normals"), ("void PreparedNormals::follow(", "follow")],
        [("rows_.reserve(count);", "tail_probe::add(tail_probe::rows, int(count));\n    tail_probe::add(tail_probe::contacts, int(contacts.size()));\n    rows_.reserve(count);")])
    cpp(src, "src/dynamics/time_stepping/SoftStep.cpp", [("void advanceFixed(", "motion")],
        [("for (auto& contact : contacts) contact.solveFriction(moving.states, settings.rollingResistance);",
          "{ tail_probe::Scope measure(tail_probe::friction); for (auto& contact : contacts) contact.solveFriction(moving.states, settings.rollingResistance); }"),
         ("for (auto& contact : contacts) contact.warmStart(moving.states);",
          "{ tail_probe::Scope measure(tail_probe::warm); for (auto& contact : contacts) contact.warmStart(moving.states); }")])
    cpp(src, "src/dynamics/time_stepping/SoftContact.cpp", [("SoftContact::SoftContact(", "prepare")])
    cpp(src, "validation/engines/ours.cpp", edits=[
        ("world.step(Real(dt));", "tail_probe::begin(); world.step(Real(dt)); tail_probe::end();"),
        ("if (overlaps) std::printf", "tail_probe::save();\n        if (overlaps) std::printf"),
        ("for (const ContactPair& pair : PairFinder(world.bodies(), world.gravity).pairs(0)) {\n            if (pair.inContact())",
         "if (!std::getenv(\"KP_TAIL_PROBE\")) for (const ContactPair& pair : PairFinder(world.bodies(), world.gravity).pairs(0)) {\n            if (pair.inContact())")])

def c_scope(text, marker, group):
    if text.count(marker) != 1:
        raise ValueError(marker)
    start = text.index("{", text.index(marker)+len(marker)) + 1
    return text[:start] + f"\n    KP_ZONE({group});" + text[start:]

def box(src, dest, root):
    cc = json.loads((root/"build-box3d-mt/compile_commands.json").read_text())
    groups = (("distance.c", [("b3DistanceOutput b3ShapeDistance(", "gjk")]),
              ("convex_manifold.c", [("void b3CollideHullsAtWidth(", "sat"), ("static bool b3BuildFaceAContact(", "clip"),
                 ("static bool b3BuildFaceBContact(", "clip"), ("static bool b3BuildEdgeContact(", "clip")]),
              ("physics_world.c", [("if ( isFast == false && recycleDistance > 0.0f", "carry")]))
    objects = []
    for name, markers in groups:
        spec = next(c for c in cc if Path(c["file"]).name == name)
        origin = Path(spec["file"]); text = origin.read_text(encoding="utf8")
        for marker, group in markers:
            text = c_scope(text, marker, group)
        if name == "physics_world.c":
            tag = "bodySimB->localCenter, transformB, isFast, taskContext->arena );"
            text = replace(text, tag, tag + "\n        ktFresh(contact->manifoldCount > 0);")
        copy = dest/name
        prefix = 'extern void ktFresh(int);\nextern int ktEnter(int);\nextern void ktLeave(int);\nstatic void ktEnd(int* p){ktLeave(*p);}\n'
        prefix += '#define KP_ZONE(kind) int ktPrevious __attribute__((cleanup(ktEnd))) = ktEnter(kt_##kind)\n'
        prefix += 'enum { kt_carry=5, kt_gjk=7, kt_sat=8, kt_clip=9 };\n'
        copy.write_text(prefix+text,encoding="utf8")
        obj = dest/(name+".obj")
        # Сохраняем флаги именно этой единицы исходной Release-сборки, включая ширину SIMD.
        command = spec["command"]
        command = re.sub(r' -o \S+ -c .+$', ' -I"'+origin.parent.as_posix()+'" -o "'+obj.as_posix()+'" -c "'+copy.as_posix()+'"', command)
        if str(copy.as_posix()) not in command:
            raise RuntimeError(spec["command"])
        subprocess.run(command, cwd=spec["directory"], check=True)
        objects.append(str(obj))
    path = src/"validation/engines/box3d.cpp"
    text = path.read_text(encoding="utf8")
    start = '#include "TailProbe.h"\nextern "C" void ktFresh(int hit){tail_probe::add(hit ? tail_probe::fresh : tail_probe::empty_pairs);}\nextern "C" int ktEnter(int g){return tail_probe::enter(g);}\nextern "C" void ktLeave(int g){tail_probe::leave(g);}\n'
    text = replace(text,"b3Profile frame{};", "b3Profile frame{}; tail_probe::begin();")
    text = replace(text,'if (std::getenv("B3_PROFILE")) stages', 'tail_probe::end();\n            if (std::getenv("B3_PROFILE")) stages')
    text = replace(text,"writeFrameProfiles(stages, counters, touch);","tail_probe::save(); writeFrameProfiles(stages, counters, touch);")
    (dest/"box-diag.cpp").write_text(start+text,encoding="utf8")
    subprocess.run(["clang++","-std=c++17","-O3","-DNDEBUG","-ffp-contract=off","-I",str(src/"validation/engines"),"-I",str(src/"validation/studies"),
                    "-I",str(root/"box3d-ref/include"),str(dest/"box-diag.cpp"),*objects,str(root/"build-box3d-mt/src/libbox3d.a"),"-lpthread","-o",str(dest/"box-diag.exe")],check=True)

if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("engine", choices=("ours","box")); parser.add_argument("source",type=Path)
    parser.add_argument("--output",type=Path); parser.add_argument("--box-root", type=Path)
    args=parser.parse_args()
    if args.engine == "ours":
        geometry(args.source); solver(args.source)
    else:
        box(args.source.resolve(), args.output.resolve(), args.box_root.resolve())
