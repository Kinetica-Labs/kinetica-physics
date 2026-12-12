"""Число итераций GJK на тех же позах и число строк с ненулевым импульсом."""
import subprocess
import sys
from pathlib import Path

studies = Path(__file__).resolve().parent
source, destination, library = (Path(arg).resolve() for arg in sys.argv[1:4])
objects = destination / "audit-objects"
objects.mkdir(exist_ok=True)
units = []


def overlay(name, changes):
    path = source / name
    text = path.read_text(encoding="utf8")
    for old, new in changes:
        if text.count(old) != 1:
            raise ValueError(f"{path}: неоднозначная точка измерения {old}")
        text = text.replace(old, new)
    cpp = objects / path.name
    cpp.write_text('#include "TailWitnessAudit.h"\n' + text, encoding="utf8")
    obj = objects / (path.stem + ".obj")
    flags = ["-std=c++17", "-O3", "-DNDEBUG", "-ffp-contract=off",
             "-I", str(source / "include"), "-I", str(studies), "-I", str(path.parent)]
    subprocess.run(["clang++", *flags, "-c", str(cpp), "-o", str(obj)], check=True)
    units.append(str(obj))


base_query = "const ClosestPoints gap = closestPoints(*a.shape, a.pose(), *b.shape, b.pose(), reach + kContactDistance);"
overlay("src/collision/ContactPair.cpp", [(base_query, base_query + """
    if (witnessTime > 0) {
        auto& audit = witness_audit::current;
        const auto va = a.linearVelocity(), vb = b.linearVelocity();
        const Real relative = std::max(Real(0), reach - witnessTime * (va.length() + vb.length() - (va - vb).length()));
        const auto limited = closestPoints(*a.shape, a.pose(), *b.shape, b.pose(), relative + kContactDistance);
        const auto narrow = closestPoints(*a.shape, a.pose(), *b.shape, b.pose(), std::min(reach, Real(witness_audit::band)) + kContactDistance);
        ++audit.queries;
        audit.iterations += gap.iterations;
        audit.relativeIterations += limited.iterations;
        audit.bandIterations += narrow.iterations;
        audit.relativeRejects += limited.beyond && !gap.beyond;
        audit.bandRejects += narrow.beyond && !gap.beyond;
    }""")])
add_pair = "found.pairs.push_back({*pair, nullptr, -1});"
overlay("src/collision/PairFinder.cpp", [(add_pair, """
        if (pair->manifold.count == 1 && pair->manifold.points[0].id == kSeparatedWitness) witness_audit::witness(key);
        """ + add_pair)])
add_row = "rows_.push_back({armA"
overlay("src/dynamics/time_stepping/PreparedNormals.cpp", [
    (add_row, """const bool witness = point.key.id == kSeparatedWitness;
            witness_audit::rows.push_back({witness, witness && point.base > witness_audit::band + kContactDistance, point.impulse > 0});
            """ + add_row),
    ("if (change == 0) continue;", """if (point.impulse + change > 0) witness_audit::rows[at - 1].active = true;
            if (change == 0) continue;""")])
overlay("validation/engines/ours.cpp", [
    ("world.step(Real(dt));", "witness_audit::begin(world.soft.speculativeDistance); world.step(Real(dt)); witness_audit::end();"),
    ("if (overlaps) std::printf", "witness_audit::save();\n        if (overlaps) std::printf")])
subprocess.run(["clang++", *units, str(library), "-lpthread", "-o", str(destination / "audit.exe")], check=True)
