"""Observe the actual body speed gate in two private solver images on shared KPSTATE1."""
import argparse
import csv
import json
import os
import subprocess
from pathlib import Path

from box3d_atom_results import trace
from box3d_atom_source import one
from box3d_linux_live_search import check, flags_for
from box3d_linux_run import COMMANDS, ENGINES, SCENES, quiet, sha


DECL = """
#ifdef __cplusplus
extern "C" {
#endif
void fastBegin(void);
void fastEnd(void);
void fastValue(int body, int flag, double limit, double poseMotion, double speedMotion, double dt);
#ifdef __cplusplus
}
#endif
"""
# The output channel is diagnostic only. It has no elapsed-time observations.
OUTPUT = """
#include <cstdio>
#include <cstdlib>
static int frame = -1;
static std::FILE* output;
extern "C" void fastBegin() {
    if (!output) {
        const char* name = std::getenv("KP_FAST_BODY_OUT");
        output = name ? std::fopen(name,"wb") : nullptr;
        if (!output) std::abort();
        std::fputs("frame,body,fast,threshold_m,pose_motion_m,speed_motion_m,dt_s\\n",output);
    }
    ++frame;
}
extern "C" void fastEnd() {
    if (!output || std::fclose(output)) std::abort();
}
extern "C" void fastValue(int body, int flag, double limit, double poseMotion, double speedMotion, double dt) {
    if (std::fprintf(output,"%d,%d,%d,%.17g,%.17g,%.17g,%.17g\\n",
                     frame,body,flag,limit,poseMotion,speedMotion,dt) < 0) std::abort();
}
"""


def instrument(text, native):
    if native:
        tag = '// Update world space inverse inertia tensor.'
        observation = ('fastValue(sim->bodyId,(sim->flags & b3_isFast)!=0,body->safetyFactor*sim->minExtent,'
                       'maxDeltaPosition,maxVelocity*timeStep,timeStep);')
    else:
        tag = 'return fast_[id] ? sweepFraction(id,bodies,delta,turn) : 1;'
        observation = 'fastValue(id,fast_[id],safety*firstExtent_[id],motion,dt*rate,dt);'
    return DECL + one(text,tag,observation+'\n    '+tag)


def driver(text, native):
    text = one(text, 'atoms.before();', 'atoms.before(); fastBegin();')
    if native:
        tag = '        play([&](double dt) {'
        mapping = 'for (size_t i=0; i<ids.size(); ++i) if (ids[i].index1-1 != int(i)) std::abort();\n'
        text = one(text,tag,mapping+tag)
    return OUTPUT + one(text, 'atoms.finish();', 'atoms.finish(); fastEnd();')


def build(args):
    out=args.out.resolve()
    out.mkdir(parents=True,exist_ok=True)
    ref=Path(os.environ.get('KP_BOX_REF','research/refs/box3d')).resolve()
    engine=Path('validation/engines').resolve()
    sources={'ours':Path('src/dynamics/box_step/Continuous.cpp').resolve(),'box':ref/'src/solver.c'}
    archives={'ours':args.kin.resolve(),'box':args.box.resolve()}
    receipt={}
    for name,source in sources.items():
        native=name=='box'
        lib=archives[name]
        flags=flags_for(lib,'box3d' if native else 'kinetica-physics','C' if native else 'CXX')
        patched=out/source.name
        patched.write_text(instrument(source.read_text(),native))
        obj=patched.with_suffix('.o')
        check(['gcc' if native else 'g++',*flags,'-I'+str(source.parent),'-c',patched,'-o',obj])
        original=args.harness/'src'/('box3d.cpp' if native else 'ours.cpp')
        cpp=out/original.name
        cpp.write_text(driver(original.read_text(),native))
        extras=['-DBOX3D_DOUBLE_PRECISION'] if '-DBOX3D_DOUBLE_PRECISION' in flags else []
        check(['g++','-std=c++17','-O3','-DNDEBUG','-ffp-contract=off','-DKP_ATOM_PREPARED_COUNTS',*extras,
               '-I'+str(engine),'-Iinclude','-I'+str(sources['ours'].parent),'-I'+str(ref/'include'),
               cpp,obj,lib,'-lpthread','-o',out/name])
        receipt[name]={p.name:sha(p) for p in (source,cpp,lib,out/name)}
        receipt[name]['patched_source']=sha(patched)
    (out/'images.json').write_text(json.dumps(receipt,indent=2)+'\n')


def read_flags(path):
    rows={}
    with path.open() as stream:
        for row in csv.DictReader(stream):
            key=int(row['frame']),int(row['body'])
            limit,pose,speed,dt=(float(row[k]) for k in ('threshold_m','pose_motion_m','speed_motion_m','dt_s'))
            flag=bool(int(row['fast']))
            if key in rows or min(limit,pose,speed)<0 or abs(dt-1/60)>1e-8 or flag!=(max(pose,speed)>limit):
                raise ValueError(f'flag, frame or formula differs: {path}/{key}')
            rows[key]=flag,limit,pose,speed
    if set(rows)!={(frame,body) for frame in range(600) for body in range(1,65)}:
        raise ValueError(f'incomplete dynamic bodies or frames: {path}')
    return rows


def observe(args,scene,source,name):
    tag=f'{scene}-{source}-{name}'
    plain=args.data/('1-'+tag)
    exe=(args.binaries/name).resolve()
    log=args.out/(tag+'.log')
    states=args.out/(tag+'.readback')
    flags=args.out/(tag+'.csv')
    tape=args.data/(scene+'-'+source+'.kpstate')
    scene_file=Path.home()/'CODE/kp-scenes'/(scene+'.txt')
    identity={'elf':sha(exe),'tape':sha(tape),'scene':sha(scene_file),'command':COMMANDS[name]}
    receipt=args.out/(tag+'.json')
    if receipt.exists():
        previous=json.loads(receipt.read_text())
        if previous['identity']==identity and all(sha(args.out/f)==d for f,d in previous['files'].items()):
            return read_flags(flags)
    env={k:v for k,v in os.environ.items() if not k.startswith(('KP_','B3_')) and k not in ('TURN','SCENE','REVERSE','SHIFT_M','POSES_OUT')}
    env.update(EDITOR_SCENE=str(scene_file),KP_THREADS='1',FRAMES='600',TRACE='1',KP_FAST_BODY_OUT=str(flags),
               KP_ATOM_REPLAY=str(tape),KP_ATOM_READBACK=str(states),KP_ATOM_CLOCK=str(args.out/(tag+'.clock')))
    if name=='box': env['B3_SPLIT']='1'
    load=quiet()
    with log.open('wb') as out:
        subprocess.run(['taskset','-c','1',exe,*COMMANDS[name]],env=env,stdout=out,stderr=subprocess.STDOUT,check=True)
    flags_by_body=read_flags(flags)
    if trace(log.read_text())!=trace(plain.with_suffix('.log').read_text()) or sha(states)!=sha(plain.with_suffix('.readback')):
        raise ValueError(f'physical replay changed: {tag}')
    receipt.write_text(json.dumps(dict(identity=identity,load_pct=load,trace_lines=600,
                                      files={p.name:sha(p) for p in (log,states,flags)}),indent=2)+'\n')
    return flags_by_body


def summarize(k,b,first):
    keys=[key for key in sorted(k) if key[0]>=first]
    counts={'both_fast':0,'k_only':0,'b_only':0,'both_slow':0}
    drivers={name:{'pose_only':0,'speed_only':0,'both_terms':0} for name in ('k_only','b_only')}
    swapped={'ours':0,'box':0}
    for key in keys:
        flags=k[key][0],b[key][0]
        name={(True,True):'both_fast',(True,False):'k_only',(False,True):'b_only',(False,False):'both_slow'}[flags]
        counts[name]+=1
        for label,own,peer in (('ours',k[key],b[key]),('box',b[key],k[key])):
            swapped[label]+=(max(own[2:])>peer[1])!=own[0]
        if name in drivers:
            _,limit,pose,speed=k[key] if flags[0] else b[key]
            reason={(True,False):'pose_only',(False,True):'speed_only',(True,True):'both_terms'}[pose>limit,speed>limit]
            drivers[name][reason]+=1
    worst=max(keys,key=lambda key:abs(k[key][1]-b[key][1]))
    diff=[key for key in keys if k[key][0]!=b[key][0]]
    return dict(frames=600-first,counts=counts,disagreements_by_term=drivers,threshold_swap_changes=swapped,
                max_threshold_difference_mm=1000*abs(k[worst][1]-b[worst][1]),
                max_threshold_at=worst,first_difference=(dict(frame_body=diff[0],kinetica=k[diff[0]],box=b[diff[0]]) if diff else None))


def capture(args):
    args.data=args.data.resolve()
    args.out=args.out.resolve()
    args.out.mkdir(parents=True,exist_ok=True)
    summary={}
    for i,scene in enumerate(SCENES):
        for j,source in enumerate(ENGINES):
            order=ENGINES if (i+j)%2==0 else ENGINES[::-1]
            rows={name:observe(args,scene,source,name) for name in order}
            summary[scene+'-'+source]={str(n):summarize(rows['ours'],rows['box'],n) for n in (0,400)}
    (args.out/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
    (args.out/'fast.done').write_text('8 physical replays, 600 frames per replay\n')


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    sub=parser.add_subparsers(dest='mode',required=True)
    for mode,fields in [('build',('harness','kin','box','out')),('capture',('binaries','data','out'))]:
        spec=sub.add_parser(mode)
        for field in fields: spec.add_argument(field,type=Path)
    args=parser.parse_args()
    (build if args.mode=='build' else capture)(args)
