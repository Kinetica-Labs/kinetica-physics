"""Собрать отдельные диагностические копии из снимка и эталонных исходников."""
from pathlib import Path
import shutil
import subprocess
import sys

OUT = Path('build/diag')
BOX = Path('research/refs/box3d')
STEP = Path('src/dynamics/box_step')
PREFIX = ['nice','-n','19','ionice','-c3','taskset','-c','10,11,22,23']
CPP = PREFIX + ['g++','-O3','-ffp-contract=off','-DNDEBUG','-std=c++17',
                '-Iengines','-Ibuild/diag','-Ivalidation/studies/parity63']
EXTERN = 'extern int requests, continuous, fastBodies, candidates, recovered;\n'


def copy(source, changes, prefix=''):
    content = source.read_text()
    for old, new in changes:
        if content.count(old) != 1:
            raise RuntimeError(f'Неоднозначная метка {old} в {source}')
        content = content.replace(old, new)
    path = OUT / source.name
    path.write_text(prefix + content)
    return str(path)


def kinetica(engine):
    program = copy(Path('build/parity.cpp'), [
        ('#include <iostream>', '#include <iostream>\n#include "AtomKinetica.h"\n#include "Stages.h"'),
        ('    int frame = 0;\n    play(', '''    int frame = 0;
    atomstudy::KineticaInput atoms(world,scene,std::atoi(std::getenv("FRAMES")));
    Stages stages;
    Watch watch;
    world.observer = &watch;
    play('''),
        ('        world.step(dt);', '''        atoms.before();
        watch.last = atoms.ledger.start();
        world.step(dt);
        atoms.ledger.stop();
        watch.report(stages,world);'''),
        ('    if (log.is_open()) log.close();','    atoms.finish();\n    stages.out.close();')
    ])
    source = Path('build/ShapePairs-'+engine+'.cpp') if engine in ('P3','P4') else STEP / 'ShapePairs.cpp'
    pairs = copy(source, [
        ('    updateCandidates();','    updateCandidates();\n    ::candidates=int(candidates_.size());'),
        ('{ pair.reach = kSpeculation; continue;', '{ ++::recovered; pair.reach = kSpeculation; continue;')
    ], EXTERN)
    sweep = copy(STEP / 'Continuous.cpp', [
        ('    return fast_[id] ?', '    ::fastBodies += fast_[id];\n    return fast_[id] ?')
    ], EXTERN)
    gjk = copy(Path('src/collision/narrowphase/Gjk.cpp'), [
        ('    return closestPointsOf(', '''    ++::requests;
    ::continuous += farther == std::numeric_limits<Real>::infinity();
    return closestPointsOf(''')
    ], EXTERN)
    subprocess.run(CPP+['-Iinclude','-I'+str(STEP),'-DKP_EQUAL_MODE','-DKP_EQUAL_PRIVATE',
                       program,pairs,sweep,gjk,'bin/'+engine+'.a','-lpthread','-o','bin/diag-'+engine],check=True)


def box():
    program = copy(Path('engines/box3d.cpp'), [
        ('#include <utility>','#include <utility>\n#include "AtomBox3D.h"\n#include "Stages.h"'),
        ('        int frameNumber = 0;', '''        int frameNumber = 0;
        atomstudy::BoxInput atoms(ids,std::atoi(std::getenv("FRAMES")));
        Stages timing;'''),
        ('            b3Profile frame{};', '            atoms.before();\n            b3Profile frame{};'),
        ('                b3World_Step(world, float(dt / split), substeps / split);', '''                atoms.ledger.start();
                b3World_Step(world, float(dt / split), substeps / split);
                atoms.ledger.stop();'''),
        ('            if (std::getenv("B3_PROFILE")) stages', '''            const auto c=b3World_GetCounters(world);
            candidates=c.awakeContactCount;
            recovered=c.recycledContactCount;
            const auto hit=touching(ids);
            timing.write(hit[0],hit[1], frame.pairs+frame.collide, frame.solverSetup+frame.prepareConstraints,
                         frame.integrateVelocities+frame.integratePositions,
                         frame.warmStart+frame.solveImpulses+frame.relaxImpulses,
                         frame.restitution+frame.storeImpulses+frame.transforms+frame.refit+frame.bullets);
            if (std::getenv("B3_PROFILE")) stages'''),
        ('        if (counts.is_open()) counts.close();','        atoms.ledger.finish();\n        timing.out.close();')
    ])
    distance = copy(BOX/'src/distance.c', [
        ('int simplexCapacity )\n{\n\t// The query runs', 'int simplexCapacity )\n{\n    ++requests;\n\t// The query runs'),
        ('b3DistanceOutput distanceOutput = b3ShapeDistance( &distanceInput, &cache, NULL, 0 );',
         '++continuous; b3DistanceOutput distanceOutput = b3ShapeDistance( &distanceInput, &cache, NULL, 0 );')
    ],EXTERN)
    solver = copy(BOX/'src/solver.c',[('sim->flags |= b3_isFast;', '++fastBodies; sim->flags |= b3_isFast;')],EXTERN)
    objects = []
    for file in [distance,solver]:
        objects.append(file+'.o')
        subprocess.run(PREFIX+['gcc','-std=gnu17','-ffp-contract=off','-O3','-DNDEBUG','-fvisibility=hidden',
                               '-I'+str(BOX/'include'),'-Ibuild/box3d/src','-I'+str(BOX/'src'),'-c',file,'-o',objects[-1]],check=True)
    subprocess.run(CPP+['-I'+str(BOX/'include'),program]+objects+['build/box3d/src/libbox3d.a','-lpthread','-o','bin/diag-B'],check=True)


if __name__ == '__main__':
    OUT.mkdir(exist_ok=True)
    for stem in ['AtomStateStream','AtomBox3D','AtomKinetica']:
        shutil.copy(Path('validation/engines')/(stem+'.h'),OUT)
    for label in sys.argv[1:]:
        box() if label == 'B' else kinetica(label)
