"""Assemble two diagnostic executables from private translation-unit copies and the baseline static libraries.

KP_ATOM_SEARCH names the per-frame CSV. KP_ATOM_SEARCH_CLOCK=0 measures just integer counts, 1 also times them.
Candidate categories cover the actual loop inputs exactly once. Detail spans can nest and are reported separately.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import re
import shlex
import subprocess

from box3d_atom_source import one


def shape_pairs(src):
    src = one(src, "SeparationMemory& apart, Distant& far, std::vector<ContactPair>& pairs) {",
              "SeparationMemory& apart, Distant& far, std::vector<ContactPair>& pairs, AtomSearchKind& kind) {")
    tag = "if (spheresApart(a, b, kSpeculation)) return false;"
    src = one(src, tag, "if (spheresApart(a, b, kSpeculation)) { kind=atomSphere; return false; }")
    src = one(src, "far.kept.push_back(entry);", "kind=atomFarCertificate; far.kept.push_back(entry);")
    src = one(src, "if (found) {", "kind=found && found->manifold.count ? atomFreshPositive : atomFreshEmpty;\n    if (found) {")
    src = one(src, "= updateShapes(bodies);", "= atomSearchTimed(atomProxyUpdate,[&]{return updateShapes(bodies);});")
    src = one(src, "    updateCandidates();", "    atomSearchTimed(atomBroadUpdate,[&]{updateCandidates();});")
    tag = "    for (const auto& candidate : candidates_) {"
    src = one(src, tag, "    atomSearchCalls[atomCandidateInput]+=candidates_.size();\n    { const AtomSearchSpan loop(atomLoop);\n"
              +tag+"\n        AtomSearchSpan candidateSpan(atomRejected);")
    src = one(src, "pair.reach = kSpeculation; continue;", "candidateSpan.kind=atomRecyclePositive; pair.reach = kSpeculation; continue;")
    src = one(src, "empty->recover(key,bodies,recycleExtent_)) continue;",
              "empty->recover(key,bodies,recycleExtent_)) { candidateSpan.kind=atomRecycleEmpty; continue; }")
    src = one(src, "boundary,apart_,far,pairs);", "boundary,apart_,far,pairs,candidateSpan.kind);")
    return one(src, "    // Каждого ключа кандидата", "    }\n    // Каждого ключа кандидата")


def contact_pair(src):
    tag = "againstPlane<adjacent>(a, b, reach, band, witnessTime, separated, plane)"
    src = one(src, tag, "atomSearchTimed(atomPlane,[&]{return "+tag+";})")
    tag = "const ClosestPoints gap = closestPoints(*a.shape, a.pose(), *b.shape, b.pose(), reach + kContactDistance);"
    src = one(src, tag, "const uint64_t distanceStart=atomSearchMark();\n    "+tag)
    tag = "if (gap.beyond || distance > reach + kContactDistance) {"
    return one(src, tag, "atomSearchRecord(gap.beyond || distance > reach + kContactDistance ? atomGjkFar : atomGjkNear,distanceStart);\n    "+tag)


def hull(src):
    for kind, tag in (("atomSatFaces","referenceFace(a.view, b.view)"),
                      ("atomSatEdges","findEdgeAbove(a, b, face, floor, margin)")):
        src = one(src, tag,"atomSearchTimed("+kind+",[&]{return "+tag+";})")
    tag = "    clip::contactPoints<false>(a.view, b.view, face,"
    src = one(src, tag, "    { const AtomSearchSpan clipping(atomClip);\n"+tag)
    src = one(src, "    constexpr Real edgeTolerance", "    }\n    constexpr Real edgeTolerance")
    tag = "    const auto& hullA = *a.hull();\n    const auto& hullB = *b.hull();"
    return one(src, tag, "    const AtomSearchSpan manifoldSpan(atomHull);\n"+tag)


def native_world(src):
    # The three disjoint exit paths and the before/after SAT counters follow fable-exact's
    # committee instrument_b3.py. Split positive/empty recycling; use a separately calibrated Linux clock.
    tag = "int prefetchEnd = endIndex - contactPrefetchDistance;"
    src = one(src, tag, tag+"\n\tatomSearchCalls[atomCandidateInput]+=(uint64_t)(endIndex-startIndex);\n"
              "\tconst uint64_t atomLoopStart=atomSearchMark();")
    tag = "if ( i < prefetchEnd )"
    src = one(src, tag, "const uint64_t atomCandidateStart=atomSearchMark();\n\t\t"+tag)
    tag = "b3SetBit( &taskContext->contactStateBitSet, contactIndex );\n\t\t\tcontinue;"
    src = one(src, tag, tag.replace("continue;", "atomSearchRecord(atomDisjoint,atomCandidateStart);\n\t\t\tcontinue;"))
    tag = "// such as material parameters.\n\t\t\t\t\tcontinue;"
    src = one(src, tag, tag.replace("continue;", "atomSearchRecord(wasTouching ? atomRecyclePositive : atomRecycleEmpty,atomCandidateStart);\n\t\t\t\t\tcontinue;"))
    tag = "// This updates solid contacts"
    src = one(src, tag, "int atomSat=taskContext->satCallCount, atomHit=taskContext->satCacheHitCount;\n\t\t"+tag)
    tag = "\n\t}\n\n\tb3TracyCZoneEnd( collide_task );"
    return one(src,tag,"""
        enum AtomSearchKind kind=touching ? atomFreshPositive : atomFreshEmpty;
        if (taskContext->satCallCount!=atomSat)
            kind=taskContext->satCacheHitCount!=atomHit ? (touching ? atomSatHitPositive : atomSatHitEmpty)
                                                       : (touching ? atomSatFullPositive : atomSatFullEmpty);
        atomSearchRecord(kind,atomCandidateStart);
    }
    atomSearchRecord(atomLoop,atomLoopStart);
    b3TracyCZoneEnd( collide_task );""")


def timed_c_function(src, name, kind):
    # GNU C scope cleanup covers every early return from the original implementation.
    prefix = r"(?m)^((?:static )?(?:void|bool|b3AxisQuery) "+name+r"\([^;{}]+?\)\s*\n\{)"
    matches = list(re.finditer(prefix,src))
    if len(matches)!=1:
        raise ValueError(f"expected one definition of {name}, found {len(matches)}")
    at = matches[0].end()
    return src[:at]+f"\n    ATOM_C_SCOPE({kind});"+src[at:]


def native_hull(src):
    tag = "b3DistanceOutput distanceOutput = b3ShapeDistance( &distanceInput, cache, NULL, 0 );"
    if src.count(tag)!=2:
        raise ValueError("expected two distance calls in convex_manifold.c")
    src = src.replace(tag,"const uint64_t atomGjkStart=atomSearchMark();\n\t"+tag+"\n\tatomSearchRecord(atomGjk,atomGjkStart);")
    src = timed_c_function(src,"b3BuildFaceAContact","atomClip")
    src = timed_c_function(src,"b3ComputeSeparatingAxisAtWidth","atomSatQuery")
    return timed_c_function(src,"b3CollideHullsAtWidth","atomHull")


C_SCOPE = """
typedef struct { enum AtomSearchKind kind; uint64_t start; } SearchScope;
static void closeSearchScope(SearchScope* s) { atomSearchRecord(s->kind,s->start); }
#define ATOM_C_SCOPE(k) SearchScope atomScope __attribute__((cleanup(closeSearchScope)))={(k),atomSearchMark()}
"""


def frame_clock(src):
    # Keep the ledger's unprofiled step and the clock/record output boundaries independent.
    if "stages.last=atoms.ledger.start();" in src:
        src = one(src,"stages.last=atoms.ledger.start();","atomSearchBeginFrame(); stages.last=atoms.ledger.start();")
    else:
        src = one(src,"atoms.ledger.start();","atomSearchBeginFrame(); atoms.ledger.start();")
    src = one(src,"atoms.ledger.stop();","atoms.ledger.stop(); atomSearchEndFrame();")
    return one(src,"atoms.finish();","atoms.finish(); atomSearchClose();")


def with_routes(src, side):
    if side=="k":
        tag = "const auto& key = candidate.key;"
        return one(src,tag,tag+"\n        const AtomRouteCandidate sample{key.data(),&candidateSpan.kind};")
    for kind in ("atomDisjoint","wasTouching ? atomRecyclePositive : atomRecycleEmpty","kind"):
        tag = "atomSearchRecord("+kind+",atomCandidateStart);"
        src = one(src,tag,tag+" atomRouteNative(shapeIdA,shapeIdB,"+kind+");")
    return src


def route_frame(src, side):
    src = one(src,"atomSearchBeginFrame();","atomRouteBegin(); atomSearchBeginFrame();")
    src = one(src,"atomSearchEndFrame();","atomSearchEndFrame(); atomRouteEnd();")
    src = one(src,"atomSearchClose();","atomSearchClose(); atomRouteClose();")
    if side=="b":
        tag = "        atomstudy::BoxInput atoms(ids,"
        src = one(src,tag,"""        for (size_t body=0;body<ids.size();++body) {
            std::vector<b3ShapeId> shapes(size_t(b3Body_GetShapeCount(ids[body])));
            const int n=b3Body_GetShapes(ids[body],shapes.data(),int(shapes.size()));
            if (n!=int(shapes.size())) throw std::runtime_error("native shape map");
            std::sort(shapes.begin(),shapes.end(),[](auto a,auto b){return a.index1<b.index1;});
            for (int part=0;part<n;++part) atomRouteMapShape(shapes[part].index1-1,int(body),part);
        }
"""+tag)
    return src


def flags_for(library, target, language):
    path = library.parent/"CMakeFiles"/(target+".dir")/"flags.make"
    options = {}
    for line in path.read_text().splitlines():
        if " = " in line:
            key,value = line.split(" = ",1)
            options[key] = shlex.split(value)
    return [word for key in ("DEFINES","INCLUDES","FLAGS") for word in options[language+"_"+key]]


def copy_source(path, dest, action, preamble=""):
    text = path.read_text(encoding="utf-8")
    patched = '#include "AtomSearchClock.h"\n'+preamble+action(text)
    dest.write_text(patched,encoding="utf-8")
    return {"source":hashlib.sha256(text.encode()).hexdigest(),"diagnostic":hashlib.sha256(patched.encode()).hexdigest()}


def check(command):
    subprocess.run([str(s) for s in command],check=True)


def build(args):
    out = args.out.resolve()
    out.mkdir(parents=True,exist_ok=True)
    eng = Path("validation/engines").resolve()
    k = Path("src").resolve()
    native = Path(os.environ.get("KP_BOX_REF","research/refs/box3d")).resolve()/"src"
    kin_flags = flags_for(args.kin,"kinetica-physics","CXX")
    box_flags = flags_for(args.box,"box3d","C")
    sources = [(k/"dynamics/box_step/ShapePairs.cpp",shape_pairs,"k"),(k/"collision/ContactPair.cpp",contact_pair,"k"),
               (k/"collision/narrowphase/HullVsHullAlgorithm.cpp",hull,"k"),(native/"physics_world.c",native_world,"b"),
               (native/"convex_manifold.c",native_hull,"b")]
    manifest = {}
    objects = {"k":[],"b":[]}
    inc = "-I"+str(eng)
    for original,edit,side in sources:
        dest = out/original.name
        code = C_SCOPE if edit==native_hull else ""
        if args.route_probe and edit in (shape_pairs,native_world):
            original_edit=edit
            edit=lambda src: with_routes(original_edit(src),side)
            code+='#include "AtomSearchKeys.h"\n'
        manifest[dest.name] = copy_source(original,dest,edit,code)
        obj = dest.with_suffix(".o")
        compiler,flags = ("g++",kin_flags) if side=="k" else ("gcc",box_flags)
        check([compiler,*flags,inc,"-I"+str(original.parent),"-c",dest,"-o",obj])
        objects[side].append(obj)
    runtime=[]
    for support in (["AtomSearchClock","AtomSearchKeys"] if args.route_probe else ["AtomSearchClock"]):
        obj=out/(support+".o")
        check(["gcc","-std=gnu17","-O3","-DNDEBUG","-c",eng/(support+".c"),"-o",obj])
        runtime.append(obj)
    for name,side,lib in (("ours","k",args.kin),("box","b",args.box)):
        file = "ours.cpp" if side=="k" else "box3d.cpp"
        driver = (lambda src: route_frame(frame_clock(src),side)) if args.route_probe else frame_clock
        before = '#include "AtomSearchKeys.h"\n' if args.route_probe else ''
        manifest[file] = copy_source(args.harness/"src"/file,out/file,driver,before)
        flags=["-std=c++17","-O3","-DNDEBUG","-ffp-contract=off","-DKP_ATOM_PREPARED_COUNTS",inc]
        flags+=["-Iinclude","-Isrc/dynamics/box_step","-I"+str(native.parent/"include")]
        if side=="b" and "-DBOX3D_DOUBLE_PRECISION" in box_flags:
            flags.append("-DBOX3D_DOUBLE_PRECISION")
        check(["g++",*flags,out/file,*objects[side],*runtime,lib,"-lpthread","-o",out/(name+".next")])
    for name in ("ours","box"):
        (out/(name+".next")).replace(out/name)
        manifest[name] = hashlib.sha256((out/name).read_bytes()).hexdigest()
    (out/"images.json").write_text(json.dumps(manifest,indent=2)+"\n")


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    for field in ("harness","kin","box","out"):
        parser.add_argument(field,type=Path)
    parser.add_argument("--route-probe",action="store_true",help="record every candidate's route on selected frames")
    build(parser.parse_args())
