"""Добавляет наблюдатель в копию исходного прибора. Исходная программа и библиотека физики остаются на месте."""
import argparse
import hashlib
import json
from pathlib import Path


def one(source, tag, replacement):
    if source.count(tag) != 1:
        raise ValueError(f'expected one insertion point: {tag}')
    return source.replace(tag, replacement)


def adapt(source, native, current=False):
    header = 'AtomBox3D.h' if native else 'AtomKinetica.h'
    marker = '#include "stress/Stress1000.h"'
    source = one(source, marker, marker + f'\n#include "{header}"')
    play = '        play([&](double dt) {'
    frames = 'std::stoi(std::getenv("FRAMES") ? std::getenv("FRAMES") : "0")'
    setup = (f'atomstudy::BoxInput atoms(ids,{frames});' if native else
             f'atomstudy::KineticaInput atoms(world,s,{frames});')
    source = one(source, play, '        '+setup+'\n'+play+'\n            atoms.before();')
    if native:
        call = '                b3World_Step(world, float(dt / split), substeps / split);'
        source = one(source, call, '                if (split!=1) throw std::logic_error("atom profile requires B3_SPLIT=1");\n'
                     '                atoms.ledger.start();\n'+call+'\n                atoms.ledger.stop();')
        end = '        writeFrameProfiles(stages, counters, touch);'
        if current:
            mark = '            if (std::getenv("B3_PROFILE")) stages.push_back'
            source = one(source, mark, '            atoms.after();\n'+mark)
        finish = '        atoms.finish();' if current else '        atoms.ledger.finish();'
        return one(source, end, finish+'\n'+end)
    call = '            world.step(Real(dt));'
    source = one(source, call, '            stages.last=atoms.ledger.start();\n'+call+'\n            atoms.ledger.stop();')
    end = '            if (stages.file) stages.finish(world);'
    source = one(source, end, '''            if (stages.file) {
                const auto totals=atoms.count();
                for (double t : stages.spent) std::fprintf(stages.file,"%.9f ",t);
                std::fprintf(stages.file,"%d %d\\n",totals.first,totals.second);
            }''')
    end = '        if (overlaps) std::printf'
    return one(source, end, '        atoms.finish();\n'+end)


def generate(folder, dest, current=False):
    dest.mkdir(exist_ok=True, parents=True)
    manifest = {}
    for filename in ('ours.cpp', 'box3d.cpp'):
        path = folder/filename
        original = path.read_bytes()
        diagnostic = adapt(original.decode('utf-8'), filename == 'box3d.cpp', current).encode()
        (dest/filename).write_bytes(diagnostic)
        manifest[filename] = dict(source=hashlib.sha256(original).hexdigest(), diagnostic=hashlib.sha256(diagnostic).hexdigest())
    (dest/'sources.json').write_text(json.dumps(manifest, indent=2)+'\n', encoding='ascii')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', type=Path)
    parser.add_argument('destination', type=Path)
    parser.add_argument('--prepared-counts', action='store_true',
                        help='observe the solved slots on the current branch and optionally write live shape-pair keys')
    args = parser.parse_args()
    generate(args.source, args.destination, args.prepared_counts)
