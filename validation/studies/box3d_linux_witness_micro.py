"""Стоимость холодных пар на одинаковых KPSTATE1. Запуск: python3 <этот файл> raw_dir report.json."""
import argparse
import csv
import json
from collections import defaultdict
from pathlib import Path

from box3d_atom_results import ENGINES, FRAMES, ROUNDS, SCENES, bounds
from box3d_geometry_atoms import digest, timings


def verify_origin(stem, r, required):
    csv_path = stem.with_suffix('.csv')
    result = {'csv_sha256': digest(csv_path.read_bytes())}
    receipt = stem.with_suffix('.done')
    if receipt.is_file() or required:
        meta = json.loads(receipt.read_text())
        identity = meta['identity']
        if identity['first'] != ('ours' if r % 2 else 'box') or identity['argv'][:3] != ['taskset','-c','1']:
            raise ValueError(f'round order or processor changed at {stem}')
        if meta['bytes'][csv_path.name] != csv_path.stat().st_size or len(meta['load_pct']) != 2:
            raise ValueError(f'incomplete input at {stem}')
        for sample in meta['load_pct']:
            if set(sample) != {'cpu1','cpu13'} or any(not 0 <= v <= 25 for v in sample.values()):
                raise ValueError(f'unadmitted processor sample at {stem}')
        result.update(exe=identity['exe'], tape=identity['tape'], scene=identity['scene'])
    with csv_path.open() as f:
        first = {}
        for row in csv.DictReader(f):
            if row['suite'] == 'fresh_tree':
                first.setdefault(int(row['frame']),row['engine'])
        if first != {i: ('K' if (i+r)%2 else 'B') for i in range(FRAMES)}:
            raise ValueError(f'wrong observed solver order at {stem}')
    return result


def add_pair(target, title, nk, nb, tk, tb):
    if nk != nb or not nk or not tb:
        raise ValueError(f'different work units for {title}: {nk}/{nb}')
    for name, value in (('calls_per_frame', nk/FRAMES), ('K_ns_per_call', tk/nk), ('B_ns_per_call', tb/nb),
                        ('K_ms_frame', tk/(FRAMES*1e6)), ('B_ms_frame', tb/(FRAMES*1e6)),
                        ('K_minus_B_ms_frame', (tk-tb)/(FRAMES*1e6)), ('K_over_B',tk/tb)):
        target[title,name].append(value)


def subset(data, engine, ops):
    return [v for (suite,e,name),v in data.items() if suite=='fresh' and engine==e and name in ops]


def blocks(data, target):
    for name in ('fresh_tree_block','fresh_narrow_block'):
        k,b = (data['wall',e,name] for e in ('K','B'))
        add_pair(target,name,k[0],b[0],k[3],b[3])
        suite = 'fresh' if name=='fresh_narrow_block' else 'fresh_tree'
        for e,wall in (('K',k),('B',b)):
            inner = sum(v[3] for (s,x,_),v in data.items() if s==suite and x==e)
            target[name,f'{e}_coverage'].append(inner/wall[3])
    k = subset(data,'K',('sphere_bound_dynamic_hulls','bounded_gjk_far','bounded_gjk_near','hull_incident_patch'))
    b = subset(data,'B',('dynamic_hull_sat_separating_axis','dynamic_hull_empty_without_far_axis','dynamic_hull_sat_clip_positive'))
    nk = data['fresh','K','sphere_bound_dynamic_hulls'][0]
    add_pair(target,'dynamic_hull_kernels',nk,sum(v[0] for v in b),sum(v[3] for v in k),sum(v[3] for v in b))
    k = data['fresh','K','static_hull_full']
    b = subset(data,'B',('static_hull_sat_separating_axis','static_hull_empty_without_far_axis','static_hull_sat_clip_positive'))
    add_pair(target,'static_hull_kernels',k[0],sum(v[0] for v in b),k[3],sum(v[3] for v in b))
    k,b = (data['carry_anchor_probe',e,'accepted_point_update'] for e in ('K','B'))
    add_pair(target,'carry_given_same_B_patches',k[0],b[0],k[3],b[3])


def report(folder, require):
    result={'receipts_required':require,'sources':{},'wall_and_kernels':{},'operations':{}}
    images=set()
    times={}
    for scene in SCENES:
        for source in ENGINES:
            group=f'{scene}-{source}'
            pair, atom, counts, inputs = defaultdict(list), defaultdict(list), {}, set()
            for r in ROUNDS:
                stem=folder/f'atoms-{r}-{group}'
                origin=verify_origin(stem,r,require); result['sources'][stem.name]=origin
                if 'exe' in origin:
                    images.add(origin['exe']); inputs.add((origin['tape'],origin['scene']))
                data,_=timings(stem.with_suffix('.csv'),{'sha256':{'csv':origin['csv_sha256']}})
                blocks(data,pair)
                times[scene,source,r]={key:v[3]/(FRAMES*1e6) for key,v in data.items()}
                for key,(n,accepted,points,ns) in data.items():
                    if key[0] in ('fresh','fresh_tree','interframe_sat_probe','carry_anchor_probe'):
                        if counts.setdefault(key,(n,accepted,points))!=(n,accepted,points):
                            raise ValueError(f'per-call counts changed at {stem} {key}')
                        atom[key].append(ns)
            result['wall_and_kernels'][group]={}
            for (suite,metric),series in pair.items():
                result['wall_and_kernels'][group].setdefault(suite,{})[metric]=bounds(series)
            result['operations'][group]={}
            for key,series in atom.items():
                n,a,p=counts[key]
                result['operations'][group]['/'.join(key)]=dict(calls=n,accepted=a,points_or_iterations=p,
                    ns_per_call=bounds([t/n for t in series]) if n else None,ms_frame=bounds([t/(FRAMES*1e6) for t in series]))
            if len(inputs)>1 or len(images)>1:
                raise ValueError(f'changed executable, state or scene at {group}')
    if require:
        result['same_native_state_heap_minus_heapb_ms_frame']=same_input(times,result['sources'])
    return result


def same_input(times,sources):
    scenes=('heap-64','heapb-64')
    if len({sources[f'atoms-{r}-{s}-box']['tape'] for s in scenes for r in ROUNDS})!=1:
        raise ValueError('cross-scene comparison requires identical KPSTATE1')
    ops=[('wall',e,'fresh_narrow_block') for e in ('K','B')]
    ops.extend(('fresh','K',op) for op in ('bounded_gjk_far','bounded_gjk_near','hull_incident_patch'))
    series={}
    for op in ops:
        series['/'.join(op)]=[times[scenes[0],'box',r][op]-times[scenes[1],'box',r][op] for r in ROUNDS]
    k,b=(series['/'.join(op)] for op in ops[:2])
    series['fresh_narrow_delta_K_minus_B']=[x-y for x,y in zip(k,b)]
    return {key:bounds(values) for key,values in series.items()}


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder',type=Path); parser.add_argument('output',type=Path)
    parser.add_argument('--require-receipts',action='store_true')
    args=parser.parse_args()
    args.output.write_text(json.dumps(report(args.folder,args.require_receipts),indent=2)+'\n')
