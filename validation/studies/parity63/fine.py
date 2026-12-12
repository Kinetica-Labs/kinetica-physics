"""Вставить счётчики в копии файлов на стенде. Программы сравнения времени не заменяются."""
from pathlib import Path
import subprocess
import instrument as lab

OUT = Path('build/fine')
BOX = lab.BOX/'src'
STEP = lab.STEP
HEADER = '#include "Probe.h"\n'
CFLAGS = ['-Ivalidation/studies/parity63','-I'+str(BOX),'-Ibuild/box3d/src','-I'+str(lab.BOX/'include')]


def wrap(source, name, timer, prefix=''):
    pos = source.index('\n{',source.index(name))+2
    return source[:pos]+'\n    KP_TIMER(scopeTimer,'+timer+'); '+prefix+source[pos:]


def b_sources():
    text = (BOX/'convex_manifold_wide.inl').read_text()
    text = wrap(text,'B3_WIDE( b3ComputeSeparatingAxis )','FaceAxes','++probe.fresh; probe.width=B3_SIMD_WIDTH;')
    key = 'const b3HullHalfEdge* halfEdgesA = b3GetHullEdges( hullA );'
    assert text.count(key)==1
    text = text.replace(key,'recordTime(&scopeTimer); scopeTimer=(Timer){tick(),EdgeAxes};\n    '+key)
    (OUT/'convex_manifold_wide.inl').write_text(text)
    text = (BOX/'convex_manifold.c').read_text()
    text = wrap(text,'static bool b3BuildFaceAContact(','ClipFace')
    text = wrap(text,'void b3CollideHullsAtWidth(','ContactCall')
    key = 'b3ReduceManifoldPoints( manifold, capacity, points, pointCount );'
    assert text.count(key)==1
    text = text.replace(key,'{ KP_TIMER(reduction,ReducePoints); '+key+' }')
    for note in ['// Cache hit, shapes are separated']:
        assert text.count(note)==3
        text = text.replace(note,'++probe.separated; '+note)
    (OUT/'convex_manifold.c').write_text(HEADER+text)
    objects = []
    for f in ['wide8.c','wide4.c','convex_manifold.c']:
        path = OUT/f
        if 'wide' in f:
            path.write_text(HEADER+(BOX/f).read_text())
        objects.append(str(path)+'.o')
        subprocess.run(lab.PREFIX+['gcc','-std=gnu17','-DNDEBUG','-O3','-ffp-contract=off','-fvisibility=hidden']
                       +CFLAGS+['-c',str(path),'-o',objects[-1]],check=True)
    return objects


def m_sources():
    # На входе файлы диагностического P1, включая счётчики GJK.
    shapes = lab.copy(Path('build/diag/ShapePairs.cpp'),[
        ('    const auto& neighbors = tree_.update', '    KP_TIMER(broad,Tree);\n    const auto& neighbors = tree_.update'),
        ('    if (const auto* entry = apart.holding(key, a, b, limit, &far.cursor, far.fresh)) {',
         '''    const SeparationMemory::Entry* entry;
    { KP_TIMER(check,CheckAxis); ++probe.calls; entry=apart.holding(key,a,b,limit,&far.cursor,far.fresh); }
    if (entry) { ++probe.hits; ++probe.separated;'''),
        ('    const auto found = examineIncidentPair(', '    KP_TIMER(nearPair,ContactCall);\n    const auto found = examineIncidentPair(')
    ],HEADER)
    hull = lab.copy(Path('src/collision/narrowphase/HullVsHullAlgorithm.cpp'),[
        ('    const SeparatingAxis face = referenceFace(a.view, b.view, margin);',
         '''    SeparatingAxis face;
    { KP_TIMER(faces,FaceAxes); ++probe.fresh; face=referenceFace(a.view,b.view,margin); }'''),
        ('    const ClipBuffers buffers(clipCapacity(a.view.shape, b.view.shape));',
         '''    Timer polygon{tick(),ClipFace};
    const ClipBuffers buffers(clipCapacity(a.view.shape, b.view.shape));'''),
        ('    constexpr Real edgeTolerance =','    recordTime(&polygon);\n    constexpr Real edgeTolerance ='),
        ('    const auto edge = findEdgeAbove(a, b, face, floor, margin);',
         '    SeparatingAxis edge;\n    { KP_TIMER(edges,EdgeAxes); edge=findEdgeAbove(a,b,face,floor,margin); }')
    ],HEADER)
    prepare = lab.copy(STEP/'Prepare.cpp',[
        ('    const auto selected=vertices(pair,bodies);',
         '    PatchIndices selected;\n    { KP_TIMER(reduce,ReducePoints); selected=vertices(pair,bodies); }')
    ],HEADER)
    return [shapes,hull,prepare,'build/diag/Continuous.cpp','build/diag/Gjk.cpp']


def build():
    OUT.mkdir(exist_ok=True)
    lab.OUT = OUT
    for engine in ['B','P1']:
        b = engine=='B'
        changes = []
        if b:
            changes.append(('        Stages timing;', '        Stages timing; Output detail;'))
            changes.append(('            candidates=c.awakeContactCount;', '''            probe.calls=c.satCallCount;
            probe.hits=c.satCacheHitCount;
            detail.write();
            candidates=c.awakeContactCount;'''))
            flags = CFLAGS
            lib = ['build/diag/distance.c.o','build/diag/solver.c.o','build/box3d/src/libbox3d.a']
        else:
            changes.append(('    Stages stages;', '    Stages stages; Output detail;'))
            changes.append(('        watch.report(stages,world);','        watch.report(stages,world); detail.write();'))
            flags = ['-Iinclude','-I'+str(STEP),'-DKP_EQUAL_MODE','-DKP_EQUAL_PRIVATE']
            lib = ['bin/P1.a']
        program = lab.copy(Path('build/diag')/('box3d.cpp' if b else 'parity.cpp'),changes,'#include "ProbeOutput.h"\n')
        units = b_sources() if b else m_sources()
        subprocess.run(lab.CPP+flags+[program]+units+lib+['-lpthread','-o','bin/fine-'+engine],check=True)


if __name__ == '__main__':
    build()
