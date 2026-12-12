"""Цена физической операции на общем KPSTATE1. Вход — сорок batch и сорок независимых plain."""
import argparse
import csv
from collections import defaultdict
from dataclasses import dataclass
from itertools import groupby
import json
from math import fsum
from pathlib import Path

from box3d_atom_results import ENGINES, ERRORS, FRAMES, ROUNDS, SCENES, bounds, trace
from box3d_linux_atoms import check_rotation, write_csv
from box3d_linux_batch_run import validate
from box3d_linux_run import COMMANDS, sha


# Первый идентификатор даёт физическое n. Следующие дают только собственные времена.
# Единица предлагаемой геометрической строки не включает пустые полосы SIMD.
MATCHES=(
    ('candidate_dispatch','candidate_shape_pair','mixed',('k_candidate_loop',),('b_collide_task',)),
    ('prepare_constraints','positive_patch','mixed',('k_prepare_contacts','k_pack_constraints'),('b_prepare_constraints',)),
    ('integrate_velocity','moving_body_substep','common',('k_integrate_velocity',),('b_integrate_velocity',)),
    ('warm_start','geometric_row_substep','common',('k_warm_start',),('b_warm_start',)),
    ('push','geometric_row_pass','common',('k_push',),('b_push',)),
    ('integrate_position','moving_body_substep','common',('k_integrate_position',),('b_integrate_position',)),
    ('relax','geometric_row_pass','common',('k_relax',),('b_relax',)),
    ('restitution','offered_geometric_row_pass','common',('k_restitution',),('b_restitution',)),
    ('store_impulses','positive_patch','common',('k_store_impulses','k_gather_packet_impulses'),('b_store_impulses',)),
    ('finalize_bodies','moving_body','mixed',('k_publish_bodies',),('b_finalize_bodies',)))

# Разные границы не означают отсутствия соответствующей физической работы внутри других пакетов.
UNMATCHED={
    'k_save_gap_poses':'separate_cache', 'k_update_shapes':'different_proxy_boundary',
    'k_update_candidates':'different_tree_boundary','k_repair_candidate_tree':'different_tree_boundary',
    'k_build_pair_filters':'separate_filter_storage','k_commit_separations':'separate_cache',
    'k_prepare_bodies':'separate_body_state','k_prepare_joints':'no_joints_on_tapes',
    'k_color_and_order':'different_graph_boundary','k_finish_motion':'ccd_gate_plus_possible_sweep',
    'b_update_pairs':'different_tree_boundary','b_generate_candidate_pairs':'different_tree_boundary',
    'b_sort_create_contacts':'different_tree_boundary','b_rebuild_trees':'different_tree_boundary',
    'b_collide_contact_indices':'separate_awake_index','b_apply_contact_state':'different_graph_boundary',
    'b_setup_solver_graph':'different_graph_boundary','b_transform_plan_and_release':'separate_scratch',
    'b_refit_trees':'different_tree_boundary','b_solve_continuous':'sweep_on_fast_bodies_only'}
SCALE=1e6*FRAMES


@dataclass
class Charge:
    unit:str
    scope:str
    n:int=0
    ns:int=0
    vacant:int=0

    def add(self,n,ns):
        self.n+=n
        if n:
            self.ns+=ns
        else:
            self.vacant+=ns

    def total(self):
        return self.ns+self.vacant

    def price(self):
        return self.ns/self.n if self.n else None


def frame_groups(frame,engine):
    side=3 if engine=='ours' else 4
    prefix='k_' if engine=='ours' else 'b_'
    available={k for k in frame if k.startswith(prefix)}
    for spec in MATCHES:
        name,unit,scope=spec[:3]
        parts=spec[side]
        for k in parts:
            available.remove(k)
        yield name,unit,scope,int(frame[parts[0]]['n']),sum(int(frame[k]['exclusive_ns']) for k in parts)
    for k in sorted(available):
        row=frame[k]
        yield k,row['unit'],UNMATCHED[k],int(row['n']),int(row['exclusive_ns'])


def collect(path,engine,moving):
    sums={}
    native={}
    prefix='k_' if engine=='ours' else 'b_'
    with path.open() as stream:
        for _,rows in groupby(csv.DictReader(stream),key=lambda row:row['frame']):
            frame={row['operation']:row for row in rows}
            for phase,factor in (('integrate_velocity',32),('integrate_position',32),
                                  ('publish_bodies' if engine=='ours' else 'finalize_bodies',1)):
                if int(frame[prefix+phase]['n'])!=moving*factor:
                    raise ValueError(f'expected all {moving} moving bodies at {phase} on this tape')
            for name,unit,kind,n,ns in frame_groups(frame,engine):
                if name not in sums:
                    sums[name]=Charge(unit,kind)
                sums[name].add(n,ns)
            for name,v in frame.items():
                if name.startswith(prefix):
                    unit=(v['unit'],v['aux_unit'])
                    counters=native.setdefault((name,*unit),[0]*6)
                    for i,col in enumerate(('calls','n','aux','exclusive_ns','inclusive_ns')):
                        counters[i]+=int(v[col])
                    if int(v['n'])==0:
                        counters[5]+=int(v['exclusive_ns'])
                elif any(int(v[k]) for k in ('calls','n','aux','exclusive_ns','inclusive_ns')):
                    raise ValueError(f'inactive engine reported activity: {path}/{name}')
    return sums,native


def verify_receipt(stem,scene,engine,tape_hash):
    rec=json.loads(stem.with_suffix('.json').read_text())
    info=rec['identity']
    env=info['env']
    a=info['args']
    if a[:3]!=['taskset','-c','1'] or a[4:]!=COMMANDS[engine] or (env['KP_THREADS'],env['FRAMES'],env['TRACE'])!=('1','600','1'):
        raise ValueError(f'executable arguments or timing protocol differ: {stem}')
    if (Path(env['EDITOR_SCENE']).name!=scene+'.txt' or (engine=='box' and env.get('B3_SPLIT')!='1')
            or {'B3_SLEEP','KP_SLEEP'}&env.keys()):
        raise ValueError(f'scene, sleep or Box3D split: {stem}')
    if info.get('input_sha256',info.get('tape_sha256'))!=tape_hash:
        raise ValueError(f'tape SHA does not match receipt: {stem}')
    if len(rec['load_pct'])!=2 or any(set(row)!={'cpu1','cpu13'} or min(row.values())<0 or max(row.values())>25 for row in rec['load_pct']):
        raise ValueError(f'HT pair was not idle: {stem}')
    for k,n in rec['bytes'].items():
        if k!=Path(k).name or n<=0 or (stem.parent/k).stat().st_size!=n:
            raise ValueError(f'raw artifact size: {stem}/{k}')
    return rec


def times(stem):
    with stem.with_suffix('.clock').open() as stream:
        rows=list(csv.DictReader(stream))
    if list(map(lambda v:int(v['frame']),rows))!=list(range(FRAMES)):
        raise ValueError(f'incomplete step clock: {stem}')
    if any(not 0<=float(row[k])<=limit for row in rows for k,limit in ERRORS.items()):
        raise ValueError(f'KPSTATE1 restoration exceeds declared tolerance: {stem}')
    maxima={k:max(float(v[k]) for v in rows) for k in ERRORS}
    return sum(round(float(v['step_ms'])*1e6) for v in rows),maxima


def read_pair_member(root,reference,ref_prefix,key,tape_hash):
    scene,src,r,engine=key
    suffix=f'{r}-{scene}-{src}-{engine}'
    base,probe=reference/(ref_prefix+suffix),root/('batch-'+suffix)
    pr=verify_receipt(probe,scene,engine,tape_hash)
    br=verify_receipt(base,scene,engine,tape_hash)
    pi,bi=pr['identity'],br['identity']
    if pi['scene_sha256']!=bi['scene_sha256']:
        raise ValueError(f'different scene: {probe}')
    if ref_prefix=='plain-' and {'KP_FRAME_STAGES','KP_ATOM_PACKING','B3_PROFILE','B3_TOUCH'}&bi['env'].keys():
        raise ValueError(f'plain control enables an observer: {base}')
    digests=[]
    for kind,hash_fn in [('readback',sha),('log',lambda p:trace(p.read_text()))]:
        h=hash_fn(probe.with_suffix('.'+kind))
        if h!=hash_fn(base.with_suffix('.'+kind)):
            raise ValueError(f'batch differs from reference in {kind}: {probe}')
        digests.append(h)
    physical=validate(probe.with_suffix('.clock'),probe.with_suffix('.batch.csv'),engine)
    if 'audit' in pr and physical!=pr['audit']:
        raise ValueError(f'physical audit changed since collection: {probe}')
    moving=int(probe.with_suffix('.bodies').read_text())
    count_source=base
    if not base.with_suffix('.bodies').exists():
        count_source=reference/suffix
        legacy=verify_receipt(count_source,scene,engine,tape_hash)['identity']
        if (legacy['scene_sha256']!=bi['scene_sha256'] or sha(count_source.with_suffix('.readback'))!=digests[0]
                or trace(count_source.with_suffix('.log').read_text())!=digests[1]):
            raise ValueError(f'independent body count belongs to different states: {count_source}')
    if moving!=int(count_source.with_suffix('.bodies').read_text()):
        raise ValueError(f'independent count of moving bodies differs: {probe}/{count_source}')
    ops,native=collect(probe.with_suffix('.batch.csv'),engine,moving)
    if sum(v.total() for v in ops.values())!=physical['exclusive_ns']:
        raise ValueError(f'operation partition does not close: {probe}')
    elf=lambda i:i.get('elf_sha256',i.get('exe_sha256'))
    stamp=dict(scene_sha=pi['scene_sha256'],tape_sha=tape_hash,readback_sha=digests[0],trace_sha=digests[1],
               batch_elf=elf(pi),reference_elf=elf(bi),reference_stage_observer=int('KP_FRAME_STAGES' in bi['env']),
               moving_body_count=moving,body_count_receipt=count_source.name+'.json',
               cpu1_first=pr['load_pct'][0]['cpu1'],cpu13_first=pr['load_pct'][0]['cpu13'],
               cpu1_second=pr['load_pct'][1]['cpu1'],cpu13_second=pr['load_pct'][1]['cpu13'],
               cpu1_plain_first=br['load_pct'][0]['cpu1'],cpu13_plain_first=br['load_pct'][0]['cpu13'],
               cpu1_plain_second=br['load_pct'][1]['cpu1'],cpu13_plain_second=br['load_pct'][1]['cpu13'],
               batch_start_utc=pr['start_utc'],reference_start_utc=br['start_utc'])
    ref_ns,errors=times(base)
    if times(probe)!=(physical['physical_ns'],errors):
        raise ValueError(f'probe and control step time or restoration audit: {probe}')
    stamp.update(errors)
    return dict(ops=ops,native=native,wall=physical['physical_ns'],ref=ref_ns,stamp=stamp)


def quantities(k,b):
    nk,nb=k.n,b.n
    ck,cb=k.price(),b.price()
    number=cost=unsplit=0.
    if nk and nb:
        number=(nk-nb)*cb
        cost=nk*(ck-cb)
    else:
        unsplit=k.ns-b.ns
    fixed=k.vacant-b.vacant
    measured=k.total()-b.total()
    if abs(measured-number-cost-fixed-unsplit)>1e-5:
        raise ValueError('signed time balance failed')
    return dict(n_k=nk/FRAMES,n_b=nb/FRAMES,c_k_ns=ck,c_b_ns=cb,k_ms=k.total()/SCALE,b_ms=b.total()/SCALE,
                delta_ms=measured/SCALE,number_ms=number/SCALE,cost_ms=cost/SCALE,
                only_one_boundary_or_exposure_ms=unsplit/SCALE,zero_exposure_ms=fixed/SCALE)


def budget(pair,outputs,key):
    names=sorted(set.union(*(set(p['ops']) for p in pair)))
    for name in names:
        src=next(p['ops'][name] for p in pair if name in p['ops'])
        k,b=(p['ops'].get(name,Charge(src.unit,src.scope)) for p in pair)
        outputs['delta'].append(dict(**key,operation=name,unit=src.unit,scope=src.scope,**quantities(k,b)))
    for e,this,other in zip(ENGINES,pair,pair[::-1]):
        wall,ref=this['wall'],this['ref']
        charges=this['ops']
        strict=mixed=0
        for name,charge in charges.items():
            if name in other['ops'] and other['ops'][name].n>0:
                strict+=charge.ns if charge.scope=='common' else 0
                mixed+=charge.ns if charge.scope=='mixed' else 0
        work=sum(c.ns for c in charges.values())
        recorded=sum(c.total() for c in charges.values())
        outputs['closure'].append(dict(**key,engine=e,step_ms=wall/SCALE,reference_ms=ref/SCALE,
            instrument_minus_reference_ms=(wall-ref)/SCALE,instrument_over_reference=wall/ref,
            named_ms=recorded/SCALE,unclocked_ms=(wall-recorded)/SCALE,named_pct=100*recorded/wall,
            exposure_priced_pct=100*work/wall,common_strict_pct=100*strict/wall,common_with_mixed_pct=100*(strict+mixed)/wall,
            one_boundary_or_zero_peer_pct=100*(work-strict-mixed)/wall,zero_exposure_pct=100*(recorded-work)/wall))
        for (name,unit,auxunit),(calls,n,aux,ns,inclusive,vacant) in this['native'].items():
            outputs['operations'].append(dict(**key,engine=e,operation=name,unit=unit,aux_unit=auxunit,calls=calls/FRAMES,
                n=n/FRAMES,aux=aux/FRAMES,c_ns=(ns-vacant)/n if n else None,exclusive_ms=ns/SCALE,
                inclusive_ms=inclusive/SCALE,zero_exposure_ms=vacant/SCALE))
        outputs['integrity'].append(dict(**key,engine=e,**this['stamp']))
    wall,ref=(pair[0][a]-pair[1][a] for a in ('wall','ref'))
    named_k,named_b=(sum(v.total() for v in p['ops'].values()) for p in pair)
    named=named_k-named_b
    deltas=outputs['delta'][-len(names):]
    value=lambda col:fsum(d[col] for d in deltas)
    if abs(named/SCALE-value('delta_ms'))>1e-10:
        raise ValueError('pair balance failed')
    outputs['balance'].append(dict(**key,step_delta_ms=wall/SCALE,reference_delta_ms=ref/SCALE,
        reference_to_instrument_delta_ms=(wall-ref)/SCALE,named_delta_ms=named/SCALE,
        unclocked_delta_ms=(wall-named)/SCALE,number_ms=value('number_ms'),cost_ms=value('cost_ms'),
        only_one_boundary_or_exposure_ms=value('only_one_boundary_or_exposure_ms'),zero_exposure_ms=value('zero_exposure_ms')))


def predict(sample,train):
    priced=measured=0.
    for name,observed in sample['ops'].items():
        all_n=sum(r['ops'][name].n for r in train)
        if all_n:
            c=sum(r['ops'][name].ns for r in train)/all_n
            priced+=observed.n*c
            measured+=observed.ns
    return priced,measured


def holdout(all_runs,key,pair,outputs):
    scene,src,r=key
    for model in ('other_four_rounds','other_three_tapes'):
        predictions=[]
        for e,obs in zip(ENGINES,pair):
            if model=='other_four_rounds':
                train=[v for (s,t,i,p),v in all_runs.items() if (s,t,p)==(scene,src,e) and i!=r]
            else:
                train=[v for (s,t,_,p),v in all_runs.items() if (s,t)!=(scene,src) and p==e]
            if len(train)!=(4 if model=='other_four_rounds' else 15):
                raise ValueError('hold-out subset is incomplete')
            predictions.append(predict(obs,train))
        k,b=predictions
        predicted=(k[0]-b[0])/SCALE
        observed=(k[1]-b[1])/SCALE
        wall=(pair[0]['wall']-pair[1]['wall'])/SCALE
        ref=(pair[0]['ref']-pair[1]['ref'])/SCALE
        outputs.append(dict(scene=scene,source=src,round=r,model=model,training_runs_per_engine=len(train),
            priced_k_observed_ms=k[1]/SCALE,priced_b_observed_ms=b[1]/SCALE,priced_k_predicted_ms=k[0]/SCALE,
            priced_b_predicted_ms=b[0]/SCALE,priced_delta_observed_ms=observed,predicted_delta_ms=predicted,
            trainable_k_pct=100*k[1]/pair[0]['wall'],trainable_b_pct=100*b[1]/pair[1]['wall'],
            priced_delta_error_ms=predicted-observed,physical_delta_ms=wall,physical_error_ms=predicted-wall,
            reference_delta_ms=ref,reference_error_ms=predicted-ref,
            reference_error_pct=100*abs(predicted-ref)/abs(ref) if ref else None))


def intervals(table,records):
    groups=defaultdict(list)
    numeric=[k for k,v in records[0].items() if k!='round' and (v is None or isinstance(v,(int,float)))]
    tags=[k for k in records[0] if k not in ('round',*numeric)]
    for row in records:
        groups[tuple(row[k] for k in tags)].append(row)
    for id,rows in groups.items():
        if {r['round'] for r in rows}!=set(ROUNDS):
            raise ValueError('missing paired rounds')
        for measure in numeric:
            values=[r[measure] for r in rows]
            interval=bounds(values)
            if interval is not None:
                yield [table,'/'.join(map(str,id)),measure,*interval]


def report(root,ref,ref_prefix,out):
    data={}
    sources={}
    checks={}
    qualified=json.loads((root/'batch.done').read_text())
    reference_images=json.loads((ref/((ref_prefix.rstrip('-') or 'replay')+'.done')).read_text())
    outputs={k:[] for k in ('operations','delta','closure','balance','holdout','integrity')}
    for scene in SCENES:
        for src in ENGINES:
            tape_sha=sha(root/f'{scene}-{src}.kpstate')
            starts={mode:[] for mode in ('batch','reference')}
            for r in ROUNDS:
                pair=[]
                for e in ENGINES:
                    key=scene,src,r,e
                    member=read_pair_member(root,ref,ref_prefix,key,tape_sha)
                    data[key]=member
                    stamp=member['stamp']
                    identity=(stamp['trace_sha'],stamp['readback_sha'],tuple(sorted((k,*v[:3]) for k,v in member['native'].items())))
                    code=(stamp['batch_elf'],stamp['reference_elf'])
                    if code!=(qualified[e],reference_images[e]):
                        raise ValueError(f'ELF differs from completion receipt: {key}')
                    if e in sources and sources[e]!=code:
                        raise ValueError(f'ELF changed between runs: {key}')
                    if (scene,src,e) in checks and checks[scene,src,e]!=identity:
                        raise ValueError(f'counts, trace or readback changed between runs: {key}')
                    sources[e]=code
                    checks[scene,src,e]=identity
                    pair.append(member)
                for mode in starts:
                    starts[mode].append([dict(start_utc=x['stamp'][mode+'_start_utc']) for x in pair])
                budget(pair,outputs,dict(scene=scene,source=src,round=r))
            for pairs in starts.values():
                check_rotation(pairs)
    for (scene,src,r,e),a in data.items():
        if e==ENGINES[0]:
            holdout(data,(scene,src,r),[a,data[scene,src,r,ENGINES[1]]],outputs['holdout'])
    out.mkdir(parents=True,exist_ok=True)
    ci=[]
    for name,records in outputs.items():
        fields=list(records[0])
        write_csv(out/f'batch-{name}.csv',fields,([r[k] for k in fields] for r in records))
        if name!='integrity':
            ci.extend(intervals(name,records))
    write_csv(out/'batch-intervals.csv',('table','group','metric','mean','lo95','hi95'),ci)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('data',type=Path)
    parser.add_argument('out',type=Path)
    parser.add_argument('--reference-data',type=Path)
    parser.add_argument('--reference-prefix',default='plain-')
    arg=parser.parse_args()
    report(arg.data,arg.reference_data or arg.data,arg.reference_prefix,arg.out)
