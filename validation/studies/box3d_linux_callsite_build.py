"""Частные копии двух приборов с отметкой настоящего вызывающего GJK и операций дерева."""
import argparse
import json
import re
from pathlib import Path

from box3d_atom_source import one
from box3d_linux_pc_build import SAMPLER, run, sha
from box3d_linux_live_search import flags_for


def scoped(s,symbol,tag,extra=''):
    pattern=r'(?m)^(?:static )?(?:int|void|bool|Real|ClosestPoints|b3DistanceOutput) '+re.escape(symbol)+r'\([^;{}]*\)\s*(?:const\s*)?\{'
    matches=list(re.finditer(pattern,s))
    if len(matches)!=1:
        raise ValueError(f'{symbol}: {len(matches)} matching definitions')
    a=matches[0].end()
    return s[:a]+'\n    CS_SCOPE('+tag+'); '+extra+'\n'+s[a:]


def k_shape(s):
    s=scoped(s,'ShapePairSearch::collect','csDiscrete')
    s=scoped(s,'ShapePairSearch::updateCandidates','csBroad')
    s=scoped(s,'ShapePairSearch::updateShapes','csProxyPoses')
    return one(s,'    shapes_.resize(n);','    csUnits(n,bodies.size());\n    shapes_.resize(n);')


def k_ccd(s):
    s=scoped(s,'ShapePairSearch::finishMotion','csMotionGate')
    return scoped(s,'ShapePairSearch::sweepFraction','csCcd')


def k_distance(s):
    s=scoped(s,'closestPoints','csGjkOther')
    tag='return closestPointsOf(a.data(), a.coreVertices(), poseA, b.data(), b.coreVertices(), poseB, farther);'
    return one(s,tag,'auto result='+tag[len('return '):]+' csUnits(result.iterations,0); return result;')


def b_distance(s):
    s=scoped(s,'b3ShapeDistance','csGjkOther')
    start=s.index('CS_SCOPE(csGjkOther)')
    # Conservative advances are separate callers of this same public query in this translation unit.
    end=s.index('\n}',start)
    body=s[start:end]
    if body.count('return distanceOutput;')!=4 or body.count('return ')!=4:
        raise ValueError('changed GJK exits')
    return s[:start]+body.replace('return distanceOutput;','csUnits(distanceOutput.iterations,0); return distanceOutput;')+s[end:]


def b_broad(s):
    s=scoped(s,'b3UpdateBroadPhasePairs','csBroad')
    tag='int crossMoveCount = staticSeedCount + kinematicSeedCount;'
    return one(s,tag,tag+' csUnits(dynamicMoveCount,crossMoveCount);')


def b_tree(s):
    for name,tag in (('Rebuild','csRebuild'),('Refit','csRefit'),('MarkProxyMoved','csMark'),('MarkProxyMovedSerial','csMark')):
        s=scoped(s,'b3DynamicTree_'+name,tag)
    start=s.index('CS_SCOPE(csRebuild)')
    end=s.index('\n}',start)
    s=s[:start]+one(s[start:end],'return leafCount;','csUnits(leafCount,0); return leafCount;')+s[end:]
    start=s.index('CS_SCOPE(csRefit)')
    end=s.index('\n}',start)
    part=one(s[start:end],'for ( int pair = tree->nodeEnd - 2;', 'csUnits(tree->nodeEnd/2,0);\n    for ( int pair = tree->nodeEnd - 2;')
    return s[:start]+part+s[end:]


def b_solver(s):
    s=scoped(s,'b3SolveContinuous','csCcd')
    return scoped(s,'b3FinalizeBodiesTask','csFinalize','csUnits(endIndex-startIndex,0);')


def tagged_sampler(path,out):
    if any(sha(path/f)!=expected for f,expected in SAMPLER.items()):
        raise ValueError('committee PC sampler SHA')
    (out/'PcSamples.h').write_bytes((path/'PcSamples.h').read_bytes())
    s=(path/'PcSamples.cpp').read_text()
    s=one(s,'struct Event {','struct Event {\n    std::atomic<int> caller{0};')
    s=one(s,'event.frame.store(frame,','event.caller.store(csCurrent,std::memory_order_relaxed);\n    event.frame.store(frame,')
    s=one(s,'frame,pc,module,offset\\n','frame,pc,module,offset,caller\\n')
    s=one(s,'storage[i].frame.load(), pc','storage[i].frame.load()/2, pc')
    s=one(s,'PRIxPTR "\\n", pc - owner->bias','PRIxPTR ",%d\\n", pc - owner->bias,storage[i].caller.load()')
    s=one(s,'std::fputs(",\\n", out)','std::fprintf(out,",,%d\\n",storage[i].caller.load())')
    (out/'PcSamples.cpp').write_text('#include "AtomCallsite.h"\n'+s)


def driver(s):
    s=one(s,'        play([&](double dt) {','        pcgate::start(unsigned(std::stoul(std::getenv("FRAMES"))));\n        play([&](double dt) {')
    normal='stages.last=atoms.ledger.start();' if 'stages.last=atoms.ledger.start();' in s else 'atoms.ledger.start();'
    s=one(s,normal,'csBegin(); pcgate::enter(); '+normal)
    s=one(s,'atoms.ledger.stop();','pcgate::leave(); atoms.ledger.stop(); csEnd();')
    return one(s,'atoms.finish();','pcgate::finish(); csFinish(); atoms.finish();')


def build(a):
    out=a.out.resolve()
    out.mkdir(parents=True,exist_ok=True)
    k=Path('src').resolve()
    b=(a.ref/'src').resolve()
    eng=Path('validation/engines').resolve()
    study=Path('validation/studies').resolve()
    tagged_sampler(a.sampler,out)
    run(['g++','-std=c++17','-O3','-I'+str(eng),'-c',out/'PcSamples.cpp','-o',out/'sample.o'])
    run(['gcc','-std=gnu17','-O3','-c',eng/'AtomCallsite.c','-o',out/'callsite.o'])
    jobs={'ours':[(k/'dynamics/box_step/ShapePairs.cpp',k_shape),(k/'dynamics/box_step/Continuous.cpp',k_ccd),
                 (k/'collision/narrowphase/Gjk.cpp',k_distance),
                 (k/'collision/CandidateMemory.cpp',lambda s:scoped(s,'CandidateMemory::place','csPlace'))],
          'box':[(b/'physics_world.c',lambda s:scoped(s,'b3Collide','csDiscrete')),(b/'solver.c',b_solver),
                 (b/'dynamic_tree.c',b_tree),(b/'broad_phase.c',b_broad),(b/'distance.c',b_distance)]}
    manifest={'sampler':SAMPLER,'tagged_sampler':sha(out/'PcSamples.cpp'),'runtime_h':sha(eng/'AtomCallsite.h'),
              'runtime_c':sha(eng/'AtomCallsite.c')}
    for engine,library,target,lang in [('ours',a.kin,'kinetica-physics','CXX'),('box',a.box,'box3d','C')]:
        library=library.resolve()
        flags=flags_for(library,target,lang)
        objs=[]
        sources={}
        for orig,action in jobs[engine]:
            dest=out/orig.name
            dest.write_text('#include "AtomCallsite.h"\n'+action(orig.read_text()))
            obj=dest.with_suffix('.o')
            run(['g++' if lang=='CXX' else 'gcc',*flags,'-g','-I'+str(eng),'-I'+str(orig.parent),'-c',dest,'-o',obj])
            objs.append(obj)
            sources[dest.name]=[sha(orig),sha(dest)]
        name='ours.cpp' if engine=='ours' else 'box3d.cpp'
        harness=a.harness/name
        if not harness.exists():
            harness=a.harness/'src'/name
        exe=out/(engine+'.next')
        dest=out/name
        dest.write_text('#include "box3d_linux_pc_gate.h"\n#include "AtomCallsite.h"\n'+driver(harness.read_text()))
        extra=['-DBOX3D_DOUBLE_PRECISION'] if '-DBOX3D_DOUBLE_PRECISION' in flags else []
        run(['g++','-std=c++17','-O3','-DNDEBUG','-ffp-contract=off','-DKP_ATOM_PREPARED_COUNTS',*extra,'-I'+str(out),
             '-I'+str(study),'-I'+str(eng),'-Iinclude','-I'+str(k/'dynamics/box_step'),'-I'+str(b.parent/'include'),
             dest,*objs,out/'sample.o',out/'callsite.o',library,'-pthread','-ldl','-lrt','-o',exe])
        manifest[engine]=dict(sources=sources,driver=sha(dest),library=sha(library),elf=sha(exe))
    for e in ('ours','box'):
        (out/(e+'.next')).replace(out/e)
    (out/'callsite-images.json').write_text(json.dumps(manifest,indent=2)+'\n')


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for name in ('harness','kin','box','sampler','out'):
        p.add_argument(name,type=Path)
    p.add_argument('--ref',type=Path,default=Path('research/refs/box3d'))
    build(p.parse_args())
