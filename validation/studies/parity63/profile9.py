"""Отдельная копия P9 с часами SAT. Запуск из p9 после instrument.py."""
from pathlib import Path
import subprocess
import instrument as lab

OUT=Path('build/price')
HEADER='#include "Probe.h"\n'


def sources():
    # hits здесь включает и обычный SeparationMemory, и успешную проверку признака.
    pairs=lab.copy(Path('build/diag/ShapePairs.cpp'),[
        ('    const auto& neighbors = tree_.update','    KP_TIMER(tree,Tree);\n    const auto& neighbors = tree_.update'),
        ('    if (const auto* entry = apart.holding(key, a, b, limit, &far.cursor, far.fresh)) {',
         '''    const SeparationMemory::Entry* entry;
    { KP_TIMER(check,CheckAxis); ++probe.calls; entry=apart.holding(key,a,b,limit,&far.cursor,far.fresh); }
    if (entry) { ++probe.hits;'''),
        ('    const auto found = examineIncidentPair(', '    KP_TIMER(nearPair,ContactCall);\n    const auto found = examineIncidentPair(')
    ],HEADER)
    cp=lab.copy(Path('src/collision/ContactPair.cpp'),[
        ('if (gap > band) {','if (gap > band) { if (prior.valid()) { ++probe.separated; ++probe.hits; }')
    ],HEADER)
    hull=lab.copy(Path('src/collision/narrowphase/HullVsHullAlgorithm.cpp'),[
        ('    const auto face=search.faces(margin);',
         '''    SeparatingAxis face;
    { KP_TIMER(faces,FaceAxes); ++probe.fresh; probe.width=search.wide ? 8 : 1; face=search.faces(margin); }'''),
        ('    const ClipBuffers buffers(clipCapacity(a.view.shape, b.view.shape));',
         '    Timer polygon{tick(),ClipFace};\n    const ClipBuffers buffers(clipCapacity(a.view.shape, b.view.shape));'),
        ('    constexpr Real edgeTolerance =','    recordTime(&polygon);\n    constexpr Real edgeTolerance ='),
        ('    const auto edge=search.edges(face,floor,margin);',
         '    SeparatingAxis edge;\n    { KP_TIMER(edges,EdgeAxes); edge=search.edges(face,floor,margin); }')
    ],HEADER)
    prepare=lab.copy(lab.STEP/'Prepare.cpp',[
        ('    const auto selected=vertices(pair,bodies);',
         '    PatchIndices selected;\n    { KP_TIMER(reduce,ReducePoints); selected=vertices(pair,bodies); }')
    ],HEADER)
    return [pairs,cp,hull,prepare,'build/diag/Continuous.cpp','build/diag/Gjk.cpp']


if __name__=='__main__':
    OUT.mkdir(exist_ok=True)
    lab.OUT=OUT
    main=lab.copy(Path('build/diag/parity.cpp'),[
        ('    Stages stages;', '    Stages stages; Output detail;'),
        ('    watch.report(stages,world);','    watch.report(stages,world); detail.write();')
    ],'#include "ProbeOutput.h"\n')
    flags=['-Iinclude','-I'+str(lab.STEP),'-DKP_EQUAL_MODE','-DKP_EQUAL_PRIVATE','-DKP_BOX_AXES']
    subprocess.run(lab.CPP+flags+[main]+sources()+['bin/P9.a','-lpthread','-o','bin/fine-P9'],check=True)
