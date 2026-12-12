"""Пять пар сравнений физических операций на CPU1 и двух входах KPSTATE1 для каждой кучи."""
import argparse
import csv
import json
import os
import subprocess
from datetime import datetime, timezone
from itertools import groupby
from pathlib import Path

from box3d_linux_run import COMMANDS, ENGINES, cases, quiet, sha
from box3d_linux_run import run as run_plain


def validate(clock_path, batch_path, engine):
    with clock_path.open() as stream:
        clock=list(csv.DictReader(stream))
    if [int(row['frame']) for row in clock]!=list(range(600)):
        raise ValueError(f'incomplete KPSTATE1 ledger: {clock_path}')
    groups=[{} for _ in clock]
    with batch_path.open() as stream:
        for raw in csv.DictReader(stream):
            frame=int(raw['frame'])
            op=raw['operation']
            if not 0<=frame<len(groups) or op in groups[frame]:
                raise ValueError(f'duplicate or invalid operation: {frame}/{op}')
            row={k:int(raw[k]) for k in ('n','aux','calls','exclusive_ns','inclusive_ns')}
            if min(row.values())<0 or row['exclusive_ns']>row['inclusive_ns']:
                raise ValueError(f'invalid time or count: {frame}/{op}')
            groups[frame][op]=row
    prefix='k_' if engine=='ours' else 'b_'
    ready=prefix+('prepare_contacts' if engine=='ours' else 'prepare_constraints')
    children=({'k_update_candidates':['k_repair_candidate_tree'],'k_publish_bodies':['k_finish_motion']} if engine=='ours'
              else {'b_update_pairs':['b_generate_candidate_pairs','b_sort_create_contacts'],
                    'b_sort_create_contacts':['b_rebuild_trees'],'b_collide_contact_indices':['b_collide_task','b_apply_contact_state'],
                    'b_transform_plan_and_release':['b_finalize_bodies'],'b_finalize_bodies':['b_solve_continuous']})
    total_ns=total_step_ns=0
    minimum_coverage=1.0
    nonempty_frames=0
    for frame,(row,ops) in enumerate(zip(clock,groups)):
        if ops.keys()!=groups[0].keys() or not ops:
            raise ValueError(f'incomplete batch schema on frame {frame}')
        step_ns=round(float(row['step_ms'])*1e6)
        measured=sum(r['exclusive_ns'] for r in ops.values())
        if not 0<measured<=step_ns:
            raise ValueError(f'physical scopes exceed step on frame {frame}: {measured}/{step_ns} ns')
        for parent,parts in children.items():
            p=ops[parent]
            if p['inclusive_ns']-p['exclusive_ns']!=sum(ops[k]['inclusive_ns'] for k in parts):
                raise ValueError(f'physical nesting identity failed: {frame}/{parent}')
        patches=ops[ready]['n']
        points=ops[ready]['aux']
        nonempty_frames+=points>0
        if not patches<=points<=4*patches:
            raise ValueError(f'convex prepared rows require 1..4 points per patch in frame {frame}')
        for op in ('warm_start','push','relax'):
            if ops[prefix+op]['n']!=32*points or ops[prefix+op]['aux']!=32*patches:
                raise ValueError(f'32 actual passes do not match the prepared rows: {frame}/{op}')
        store=ops[prefix+'store_impulses']
        if (store['n'],store['aux'])!=(patches,points):
            raise ValueError(f'prepared and stored constraints differ: {frame}')
        total_ns+=measured
        total_step_ns+=step_ns
        minimum_coverage=min(minimum_coverage,measured/step_ns)
    if not nonempty_frames:
        raise ValueError('no positive constraints processed')
    return dict(physical_ns=total_step_ns,exclusive_ns=total_ns,coverage=total_ns/total_step_ns,
                minimum_frame_coverage=minimum_coverage,positive_frames=nonempty_frames)


def run(folder,stem,scene,source,engine,exe,digest):
    scene_file=Path.home()/'CODE/kp-scenes'/(scene+'.txt')
    tape=folder/f'{scene}-{source}.kpstate'
    command=['taskset','-c','1',str(exe),*COMMANDS[engine]]
    paths={k:folder/(stem+suffix) for k,suffix in [('FRAME_TIMES_OUT','.frames'),('KP_ATOM_BATCH','.batch.csv'),
           ('KP_ATOM_CLOCK','.clock'),('KP_ATOM_BODIES','.bodies'),('KP_ATOM_READBACK','.readback')]}
    env=dict(KP_THREADS='1',TRACE='1',FRAMES='600',KP_ATOM_REPLAY=str(tape),EDITOR_SCENE=str(scene_file))
    if engine=='box':
        env['B3_SPLIT']='1'
        env['B3_PROFILE']='1'
        env['B3_TOUCH']='1'
        paths['B3_FRAMES_OUT']=folder/(stem+'.stages')
    env.update({k:str(v) for k,v in paths.items()})
    receipt=folder/(stem+'.json')
    identity=dict(elf_sha256=digest,scene_sha256=sha(scene_file),tape_sha256=sha(tape),args=command,env=env)
    if receipt.exists():
        previous=json.loads(receipt.read_text())
        if previous['identity']!=identity:
            raise ValueError(f'changed binary, environment or input: {stem}')
        if all((folder/k).is_file() and (folder/k).stat().st_size==v for k,v in previous['bytes'].items()):
            return
    clean={k:v for k,v in os.environ.items() if not k.startswith(('B3_','KP_'))}
    for k in ('SHIFT_M','TURN','REVERSE','SCENE','POSES_OUT'):
        clean.pop(k,None)
    log=folder/(stem+'.log')
    record=dict(identity=identity,load_pct=quiet(),start_utc=datetime.now(timezone.utc).isoformat())
    with log.open('wb') as stream:
        subprocess.run(command,env={**clean,**env},stdout=stream,stderr=subprocess.STDOUT,check=True)
    record['end_utc']=datetime.now(timezone.utc).isoformat()
    record['audit']=validate(paths['KP_ATOM_CLOCK'],paths['KP_ATOM_BATCH'],engine)
    record['bytes']={p.name:p.stat().st_size for p in [log,*paths.values()]}
    if not all(record['bytes'].values()):
        raise ValueError(f'empty output: {stem}')
    tmp=receipt.with_suffix('.tmp')
    tmp.write_text(json.dumps(record,indent=2)+'\n')
    tmp.replace(receipt)
    print(stem,record['audit'],flush=True)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    for name in ('folder','ours','box'):
        parser.add_argument(name,type=Path)
    parser.add_argument('--reference',type=Path,help='Directory of observer-free ours and box replay binaries')
    parser.add_argument('--rounds',type=int,choices=range(1,6),default=5)
    args=parser.parse_args()
    folder=args.folder.resolve()
    images={k:v.resolve() for k,v in zip(ENGINES,(args.ours,args.box))}
    hashes={k:sha(v) for k,v in images.items()}
    reference={k:(args.reference/k).resolve() for k in ENGINES} if args.reference else {}
    reference_sha={k:sha(v) for k,v in reference.items()}
    for pair_index,(_,rows) in enumerate(groupby(cases('batch'),key=lambda r:r[0].rsplit('-',1)[0])):
        pair=list(rows)
        round_number=int(pair[0][0].split('-')[1])
        if round_number>args.rounds:
            break
        # Keep both engines adjacent within each pair, rotate the two instruments as well.
        modes=('batch','plain') if (round_number+pair_index)%2 else ('plain','batch')
        for mode in (modes if reference else ('batch',)):
            for stem,scene,source,engine in pair:
                if mode=='batch':
                    run(folder,stem,scene,source,engine,images[engine],hashes[engine])
                else:
                    run_plain('plain',folder,stem.replace('batch-','plain-',1),scene,source,engine,
                              reference[engine],reference_sha[engine])
    if args.rounds==5:
        (folder/'batch.done').write_text(json.dumps(hashes)+'\n')
        if reference:
            (folder/'plain.done').write_text(json.dumps(reference_sha)+'\n')


if __name__=='__main__':
    main()
