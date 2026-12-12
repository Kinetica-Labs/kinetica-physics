"""Штатные 5 смен порядка на двух лентах, в обработчике SIGPROF виден действительный вызывающий."""
import argparse
import csv
import json
import os
import subprocess
from datetime import datetime, timezone
from pathlib import Path

from box3d_atom_results import trace
from box3d_linux_batch_results import times
from box3d_linux_run import COMMANDS, ENGINES, cases, quiet, sha


TAGS=('outside','discrete','motion_gate','ccd','broad','proxy_poses','k_place_proxy','b_mark_proxy',
      'rebuild','refit','finalize','gjk_discrete','gjk_ccd','gjk_other')


def census(path):
    rows=[]
    with path.open() as f:
        for i,r in enumerate(csv.DictReader(f)):
            frame,index=divmod(i,len(TAGS))
            if (int(r['frame']),int(r['code']),r['tag'])!=(frame,index,TAGS[index]):
                raise ValueError(f'{path}: tag enumeration at row {i}')
            if index==0:
                rows.append({})
            fields=tuple(int(r[k]) for k in ('calls','first','second'))
            if min(fields)<0 or (fields[0]==0 and any(fields)):
                raise ValueError(f'{path}: invalid counts {fields}')
            rows[-1][r['tag']]=fields
    if len(rows)!=600 or len(rows[-1])!=len(TAGS):
        raise ValueError(f'{path}: incomplete counters')
    return rows


def same_physics(stem,base):
    if sha(stem.with_suffix('.readback'))!=sha(base.with_suffix('.readback')):
        raise ValueError(f'{stem}: different restored public state')
    actual=trace(stem.with_suffix('.log').read_text())
    if actual!=trace(base.with_suffix('.log').read_text()):
        raise ValueError(f'{stem}: different output trajectory')
    return actual


def run(folder,plain,stem,scene,source,engine,exe,digest):
    frame_file=folder/(stem+'.frames')
    clock=folder/(stem+'.clock')
    counts=folder/(stem+'.calls.csv')
    readback=folder/(stem+'.readback')
    sample=folder/(stem+'.pc.csv')
    timer=Path(str(sample)+'.meta.json')
    cpu=Path(str(sample)+'.cpu.csv')
    log=folder/(stem+'.log')
    tape=folder/(scene+'-'+source+'.kpstate')
    scene_file=Path.home()/'CODE/kp-scenes'/(scene+'.txt')
    circle=int(stem.split('-')[1])
    command=['taskset','-c','1',str(exe),*COMMANDS[engine]]
    env=dict(TRACE='1',FRAMES='600',KP_THREADS='1',EDITOR_SCENE=str(scene_file),KP_ATOM_REPLAY=str(tape),
             FRAME_TIMES_OUT=str(frame_file),KP_ATOM_CLOCK=str(clock),KP_ATOM_READBACK=str(readback),
             KP_CALLSITE_COUNTS=str(counts),KP_SAMPLE_OUT=str(sample),KP_SAMPLE_PERIOD_US='1000',
             KP_SAMPLE_PHASE_US=str(100*(2*circle-1)))
    if engine=='box':
        env['B3_SPLIT']='1'
    base=plain/stem.replace('callsite-','plain-',1)
    signed=json.loads(base.with_suffix('.json').read_text())['identity']
    identity=dict(exe_sha256=digest,scene_sha256=sha(scene_file),input_sha256=sha(tape),args=command,env=env)
    if any(identity[k]!=signed[k] for k in ('input_sha256','scene_sha256')):
        raise ValueError(f'{base}: clean input/scene differs')
    receipt=folder/(stem+'.json')
    files=[frame_file,clock,counts,readback,sample,timer,cpu,log]
    if receipt.exists():
        previous=json.loads(receipt.read_text())
        if previous['identity']!=identity:
            raise ValueError(f'changed binary, phase or input: {stem}')
        if all(p.is_file() and p.stat().st_size==previous['bytes'].get(p.name) for p in files):
            return
    clean={k:v for k,v in os.environ.items() if not k.startswith(('KP_','B3_'))}
    for k in ('SHIFT_M','TURN','REVERSE','SCENE','POSES_OUT'):
        clean.pop(k,None)
    rec=dict(identity=identity,load_pct=quiet(),start_utc=datetime.now(timezone.utc).isoformat())
    with log.open('wb') as stream:
        subprocess.run(command,env={**clean,**env},stdout=stream,stderr=subprocess.STDOUT,check=True)
    rec['end_utc']=datetime.now(timezone.utc).isoformat()
    rec['trace_sha256']=same_physics(folder/stem,base)
    rec['readback_sha256']=sha(readback)
    _,rec['restore_max_error']=times(folder/stem)
    census(counts)
    frames=frame_file.read_text().splitlines()
    if len(frames)!=600 or frames[-1].split(',')[0]!='599':
        raise ValueError(f'{stem}: incomplete frame trace')
    rec['bytes']={p.name:p.stat().st_size for p in files}
    if not all(rec['bytes'].values()):
        raise ValueError(f'empty artifact: {stem}')
    tmp=receipt.with_suffix('.tmp')
    tmp.write_text(json.dumps(rec,indent=2)+'\n')
    tmp.replace(receipt)
    print(stem,rec['trace_sha256'],flush=True)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    for name in ('folder','ours','box'):
        parser.add_argument(name,type=Path)
    parser.add_argument('--plain',type=Path,help='directory with signed plain- controls; by default folder')
    parser.add_argument('--rounds',type=int,choices=range(1,6),default=5)
    a=parser.parse_args()
    folder=a.folder.resolve()
    plain=(a.plain or folder).resolve()
    images={k:v.resolve() for k,v in zip(ENGINES,(a.ours,a.box))}
    hashes={k:sha(v) for k,v in images.items()}
    for stem,scene,source,engine in cases('callsite'):
        if int(stem.split('-')[1])>a.rounds:
            break
        run(folder,plain,stem,scene,source,engine,images[engine],hashes[engine])
    if a.rounds==5:
        (folder/'callsite.done').write_text(json.dumps(hashes)+'\n')
