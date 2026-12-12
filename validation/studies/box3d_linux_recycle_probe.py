"""Build a separate K-only positive-recycling refusal counter for the existing KPSTATE1 harness."""
import argparse
import hashlib
import json
from pathlib import Path

from box3d_atom_source import one
from box3d_linux_live_search import check, flags_for


def shape_pairs(src):
    tag = '        const bool reusable = !newGeometry && !fast_[key[0]] && !fast_[key[1]];'
    src = one(src, tag, tag+'\n        atomreuse::candidate(key,cursor<memory.size() && memory[cursor].key==key,'
              'newGeometry,layoutChanged_,fast_[key[0]],fast_[key[1]]);')
    tag = '        if (!touching && empty) empty->remember(key,a,b);'
    return one(src, tag, '        if (touching) atomreuse::found(pairs.back().manifold.count);\n'+tag)


def recycle(src):
    for test,cause in (('index == cache_.size() || cache_[index].key != key','keyMismatch'),
                       ('!sameShapes(e,a,b,key)','shape')):
        src = one(src, f'if ({test}) return false;',
                  f'if ({test}) {{ atomreuse::refusal(atomreuse::Cause::{cause}); return false; }}')
    call = 'e.reference.fits(a,b,extents_[key[0]],extents_[key[1]],kRecycleDistance)'
    return one(src, 'if (!'+call+') return false;',
               'atomreuse::inspectingPose=true;\n    const bool fits='+call+';\n'
               '    atomreuse::inspectingPose=false;\n    if (!fits) return false;')


def relative_pose(src):
    for test,cause in (('std::min(ca*ca,cb*cb)<=cosHalfAngleSquared','angle'),
                       ('d2>=tolerance*tolerance','distance')):
        src = one(src, f'if ({test}) return false;',
                  f'if ({test}) {{ atomreuse::poseFailure(atomreuse::Cause::{cause}); return false; }}')
    return one(src,'return 4*arc.lengthSquare()<slack*slack;',
               'const bool fits=4*arc.lengthSquare()<slack*slack;\n'
               '    if (!fits) atomreuse::poseFailure(atomreuse::Cause::arc);\n    return fits;')


def prepare(src):
    tag = '        takePoints(c,entry,last,pair,bodies,states,gaps,warmScale);'
    return one(src, tag, tag+'\n        atomreuse::prepared(key,pair.manifold.count,c.count,pair.recycledIndex>=0);')


def harness(src):
    tag = '        play([&](double dt) {'
    src = one(src,tag,'        atomreuse::open();\n'+tag)
    src = one(src,'atoms.before();','atoms.before(); atomreuse::begin();')
    src = one(src,'atoms.ledger.stop();','atoms.ledger.stop();\n'
              '            { const auto& solved=kp::StepObserver::boxStep(world);'
              ' atomreuse::end(solved.solvedContacts(),solved.solvedPoints()); }')
    return one(src,'atoms.finish();','atoms.finish(); atomreuse::finish();')


def counterfactual(src,name):
    if name=='ShapePairs.cpp':
        tag='        if (touching) atomreuse::found(pairs.back().manifold.count);'
        return one(src,tag,'        atomwhatif::observe(recycled,cursor,key,touching ? pairs.back().manifold.count : 0);\n'+tag)
    if name=='Prepare.cpp':
        tag='        atomreuse::prepared(key,pair.manifold.count,c.count,pair.recycledIndex>=0);'
        return one(src,tag,tag+'\n        if (pair.recycledIndex<0) atomwhatif::actual(key,entry,bodies[c.a].position);')
    if name=='ours.cpp':
        for old,new in [('atomreuse::open();','atomreuse::open(); atomwhatif::open();'),
                        ('atomreuse::end(solved.solvedContacts(),solved.solvedPoints());',
                         'atomreuse::end(solved.solvedContacts(),solved.solvedPoints()); atomwhatif::end();'),
                        ('atomreuse::finish();','atomreuse::finish(); atomwhatif::finish();')]:
            src=one(src,old,new)
    return src


def build(args):
    source = Path('src/dynamics/box_step').resolve()
    engines = Path('validation/engines').resolve()
    args.out.mkdir(parents=True,exist_ok=True)
    flags = flags_for(args.kin,'kinetica-physics','CXX')
    inc = ['-I'+str(engines),'-I'+str(source)]
    objects, sources = [], [args.kin,engines/'AtomRecycleCause.h']
    header='AtomRecycleCause.h'
    if args.counterfactual:
        header='AtomRecycleWhatIf.h'
        sources.append(engines/header)
    changes = [('ShapePairs.cpp',shape_pairs),('Recycle.cpp',recycle),('EmptyMemory.cpp',relative_pose),('Prepare.cpp',prepare)]
    for name, transform in changes+[('ours.cpp',harness)]:
        original = args.harness/'src'/name if name=='ours.cpp' else source/name
        private = args.out/name
        code=transform(original.read_text())
        if args.counterfactual:
            code=counterfactual(code,name)
        private.write_text(f'#include "{header}"\n'+code)
        sources.extend((original,private))
        if name!='ours.cpp':
            obj = private.with_suffix('.o')
            check(['g++',*flags,*inc,'-c',private,'-o',obj])
            objects.append(obj)
    exe = args.out/'ours'
    check(['g++','-std=c++17','-O3','-DNDEBUG','-ffp-contract=off','-DKP_ATOM_PREPARED_COUNTS',
           *inc,'-Iinclude',args.out/'ours.cpp',*objects,args.kin,'-lpthread','-o',exe.with_suffix('.next')])
    exe.with_suffix('.next').replace(exe)
    hashes = {str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in [*sources,exe]}
    (args.out/'images.json').write_text(json.dumps(hashes,indent=2)+'\n')


if __name__=='__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    for arg in ('harness','kin','out'):
        cli.add_argument(arg,type=lambda s:Path(s).resolve())
    cli.add_argument('--counterfactual',action='store_true',help='use a separate output directory for the passive copy of recover')
    build(cli.parse_args())
