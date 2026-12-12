"""Four deterministic positive-recycling count replays, validated against the original replay and search ledgers."""
import argparse
from collections import Counter
import csv
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import subprocess

from box3d_linux_ccd_capture import save, traces
from box3d_linux_run import COMMANDS, SCENES, quiet, sha


CAUSES=('other','no_prior_positive','layout','geometry','fast_a','fast_b','fast_both',
        'key_mismatch','shape_or_local_placement','angle','translation','arc')


def expected_search(path):
    result={op:{} for op in ('fresh_positive','recycle_positive')}
    with path.open() as file:
        for r in csv.DictReader(file):
            if r['level']=='candidate' and r['operation'] in result:
                entries=result[r['operation']]
                frame=int(r['frame'])
                if frame in entries:
                    raise ValueError('duplicate reference frame')
                entries[frame]=int(r['calls'])
    if any(set(rows)!=set(range(600)) for rows in result.values()):
        raise ValueError(f'{path}: missing reference frames')
    return result


def audit(files, reference):
    fresh=expected_search(reference['search'])
    counts=Counter()
    with reference['packing'].open() as packed, files['totals'].open() as totals:
        actual=list(csv.DictReader(totals)); baseline=list(csv.DictReader(packed))
    if len(actual)!=600 or len(baseline)!=600:
        raise ValueError('incomplete program run')
    for frame,(raw,b) in enumerate(zip(actual,baseline)):
        r={k:int(v) for k,v in raw.items()}
        if not (r['frame']==frame==int(b['frame']) and
                r['fresh_positive']==sum(r[c] for c in CAUSES)==fresh['fresh_positive'][frame] and
                r['recycled']==int(b['recycled'])==fresh['recycle_positive'][frame] and
                r['solver_patches']==int(b['patches']) and r['solver_rows']==int(b['rows'])):
            raise ValueError(f'reuse counters disagree at frame {frame}: {r}')
        counts.update({k:v for k,v in r.items() if k!='frame'})
    if traces(files['log'],600)!=traces(reference['log'],600) or sha(files['readback'])!=sha(reference['readback']):
        raise ValueError('probe changed replay state or TRACE')
    return dict(frames=600,trace_lines_exact=600,readback_exact=True,totals=counts)


def launch(args,scene,source):
    name=f'{scene}-{source}'
    tape=args.data/(name+'.kpstate')
    old=f'1-{name}-ours'
    reference={k:args.replay/(old+'.'+k) for k in ('log','readback','packing')}
    reference['search']=args.search/('search-count-'+old+'.search.csv')
    scene_file=args.scenes/(scene+'.txt')
    prefix=args.out/name
    files={k:Path(str(prefix)+s) for k,s in dict(events='.events.csv',totals='.totals.csv',log='.log',
                                                 readback='.readback',clock='.clock').items()}
    if args.counterfactual:
        files['whatif']=Path(str(prefix)+'.whatif.csv')
    identity=dict(exe_sha256=sha(args.exe),input_sha256=sha(tape),scene_sha256=sha(scene_file),
                  references={k:sha(p) for k,p in reference.items()})
    receipt=Path(str(prefix)+'.json')
    if receipt.is_file():
        old=json.loads(receipt.read_text())
        if old['identity']!=identity:
            raise ValueError(f'{receipt}: different executable, tape or validation data')
        if all(p.is_file() and sha(p)==old['outputs'][k] for k,p in files.items()):
            return old['audit']
    env={k:v for k,v in os.environ.items() if not k.startswith(('KP_','B3_'))}
    for k in ('SHIFT_M','TURN','SCENE','REVERSE','RENUMBER','VARIANT','FRAME_TIMES_OUT','POSES_OUT','GRAVITY'):
        env.pop(k,None)
    env.update(EDITOR_SCENE=str(scene_file),TRACE='1',FRAMES='600',KP_THREADS='1',KP_REUSE_OUT=str(prefix),
               KP_ATOM_REPLAY=str(tape),KP_ATOM_CLOCK=str(files['clock']),KP_ATOM_READBACK=str(files['readback']))
    command=['taskset','-c','1',str(args.exe),*COMMANDS['ours']]
    samples=quiet()
    start=datetime.now(timezone.utc).isoformat()
    with files['log'].open('wb') as log:
        subprocess.run(command,env=env,stdout=log,stderr=subprocess.STDOUT,check=True)
    result=audit(files,reference)
    if args.counterfactual:
        from box3d_linux_recycle_whatif_results import details
        result['counterfactual']=details(files['whatif'],result['totals'])
    save(receipt,dict(identity=identity,command=command,load_pct=samples,start_utc=start,audit=result,
                      outputs={k:sha(p) for k,p in files.items()}))
    print(name,result['totals'],flush=True)
    return result


def study(args):
    os.sched_setaffinity(0,{1})
    args.out.mkdir(parents=True,exist_ok=True)
    done=args.out/'recycle.done'
    if done.exists():
        done.unlink()
    result={}
    for scene in SCENES:
        for source in ('box','ours'):
            result[f'{scene}-{source}']=launch(args,scene,source)
    summary=args.out/'recycle-summary.json'
    save(summary,result)
    save(done,dict(sha256=sha(summary),exe_sha256=sha(args.exe),frames=600,runs=4))


if __name__=='__main__':
    cli=argparse.ArgumentParser(description=__doc__)
    for arg in ('exe','data','out'):
        cli.add_argument(arg,type=lambda s:Path(s).resolve())
    for arg in ('search','replay'):
        cli.add_argument('--'+arg,type=lambda s:Path(s).resolve())
    cli.add_argument('--scenes',type=Path,default=Path.home()/'CODE/kp-scenes')
    cli.add_argument('--counterfactual',action='store_true',help='audit counterfactual keys, geometry, feature sets and row counts')
    args=cli.parse_args()
    args.search=args.search or args.data
    args.replay=args.replay or args.data
    study(args)
