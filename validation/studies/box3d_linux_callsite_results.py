"""Начисляет выборку фактическому контексту сигнала и независимо символизирует общий код GJK."""
import argparse
import csv
import json
import re
from collections import Counter, defaultdict
from itertools import islice
from pathlib import Path

from box3d_atom_results import BODY_COUNT, ENGINES, FRAMES, ROUNDS, SCENES, WIRE, body_values
from box3d_linux_atoms import check_rotation, receipt, write_csv
from box3d_linux_batch_results import times
from box3d_linux_callsite_run import TAGS, census, same_physics
from box3d_linux_pc_results import HULL_SCENES, symbols
from box3d_linux_run import sha
from box3d_results import interval


# Только имена, в доказанной области которых выполняется GJK. Общее преобразование/sqrt сюда не входит.
KERNEL={'ours':re.compile(r'\bkp::(?:closestPoints(?:Of)?\s*\(|gjk::)'),
        'box':re.compile(r'\bb3(?:ShapeDistance|SolveSimplex[234]|ComputeWitnessPoints)\b')}
QUERY_TAGS=('gjk_discrete','gjk_ccd','gjk_other')
# <tag, индекс поля calls/first/second, операция и поле уже опубликованного независимого прибора>
BATCH={'ours':(('proxy_poses',1,'k_update_shapes','n'),('proxy_poses',2,'k_update_shapes','aux'),
               ('k_place_proxy',0,'k_repair_candidate_tree','n'),('ccd',0,'k_finish_motion','aux')),
       'box':(('ccd',0,'b_solve_continuous','n'),('finalize',1,'b_finalize_bodies','n'),
              ('broad',1,'b_generate_candidate_pairs','n'),('broad',2,'b_generate_candidate_pairs','aux'),
              ('refit',1,'b_refit_trees','n'),('rebuild',1,'b_rebuild_trees','n'))}


def pose_changes(tape,scene):
    # Счёт общих входных преобразований на 599 переходах KPSTATE1, независимо от внутренних деревьев.
    parts=[]
    dynamic=[]
    for line in scene.read_text().splitlines():
        words=line.split()
        if not words:
            continue
        if words[0]=='world':
            break
        if words[0]=='body':
            weight='inverse_mass' if 'inverse_mass' in words else 'density'
            dynamic.append(float(words[words.index(weight)+1])>0)
            parts.append(0)
        elif words[0]=='part':
            parts[-1]+=1
    if len(parts)!=BODY_COUNT or sum(parts)!=769 or sum(dynamic)!=64:
        raise ValueError(f'{scene}: unexpected registered bodies/parts')
    data=body_values(tape.read_bytes(),WIRE)
    previous=list(islice(data,BODY_COUNT))
    moved_bodies=moved_parts=0
    for _ in range(1,FRAMES):
        current=list(islice(data,BODY_COUNT))
        for i,(a,b) in enumerate(zip(previous,current,strict=True)):
            turn=a[3:7]!=b[3:7] and a[3:7]!=tuple(-x for x in b[3:7])
            if dynamic[i] and (a[:3]!=b[:3] or turn):
                moved_bodies+=1
                moved_parts+=parts[i]
        previous=current
    return FRAMES-1,sum(dynamic),sum(parts[i] for i in range(BODY_COUNT) if dynamic[i]),moved_bodies,moved_parts


def independent(root,prefix,engine,frames):
    path=root/('batch-'+prefix+'.batch.csv')
    checks=Counter()
    with path.open() as f:
        for row in csv.DictReader(f):
            for tag,i,op,field in BATCH[engine]:
                if row['operation']!=op:
                    continue
                at=int(row['frame'])
                observed=frames[at][tag][i]
                if observed!=int(row[field]):
                    raise ValueError(f'{path}: {at} {op}/{field}={row[field]} {tag}={observed}')
                checks[(tag,field)]+=1
    if not all(v==FRAMES for v in checks.values()) or len(checks)!=len(BATCH[engine]):
        raise ValueError(f'{path}: comparator missing one or more operations ({checks})')
    if engine=='ours':
        counts=[0]*FRAMES
        path=root/('search-count-'+prefix+'.search.csv')
        with path.open() as f:
            for row in csv.DictReader(f):
                if row['operation'] in ('gjk_far','gjk_near'):
                    counts[int(row['frame'])]+=int(row['calls'])
        if counts!=[f['gjk_discrete'][0] for f in frames]:
            at=next(i for i,v in enumerate(counts) if v!=frames[i]['gjk_discrete'][0])
            raise ValueError(f'{path}: discrete calls differ at {at}: {counts[at]} vs {frames[at]["gjk_discrete"][0]}')


def samples(stem,phase):
    path=stem.with_suffix('.pc.csv')
    meta=json.loads(Path(str(path)+'.meta.json').read_text())
    hits=Counter()
    with path.open() as f:
        for r in csv.DictReader(f):
            tag,index=int(r['caller']),int(r['frame'])
            if not 0<=tag<len(TAGS) or not 0<=index<FRAMES:
                raise ValueError(f'{path}: invalid PC context')
            pc=int(r['offset'],16) if r['module']=='[exe]' else r['module']
            hits[(TAGS[tag],pc)]+=1
    cpu=Path(str(path)+'.cpu.csv')
    with cpu.open() as f:
        clocks=list(csv.DictReader(f))
    if [int(r['frame']) for r in clocks]!=list(range(FRAMES)) or min(int(r['step_thread_cpu_ns']) for r in clocks)<=0:
        raise ValueError(f'{cpu}: invalid frame CPU clocks')
    if (not hits or sum(hits.values())!=meta['samples_in_step'] or meta['buffer_dropped'] or meta['foreign_signals']
            or (meta['clock'],meta['signal'],meta['period_us'],meta['phase_us'])!=('CLOCK_THREAD_CPUTIME_ID','SIGPROF',1000,phase)):
        raise ValueError(f'{path}: invalid signal census')
    return hits,sum(int(r['step_thread_cpu_ns']) for r in clocks),meta


def run_info(raw,plain,prior,scene,source,engine,r,images):
    suffix=f'{r}-{scene}-{source}-{engine}'
    stem=raw/('callsite-'+suffix)
    base=plain/('plain-'+suffix)
    tape=sha(raw/f'{scene}-{source}.kpstate')
    rec=receipt(stem,scene,engine,images,tape.upper())
    pi=rec['identity']
    br=json.loads(base.with_suffix('.json').read_text())['identity']
    if pi['scene_sha256'].lower()!=HULL_SCENES[scene] or pi['scene_sha256']!=br['scene_sha256'] or tape!=br['input_sha256']:
        raise ValueError(f'{stem}: different scene/poses')
    if {'KP_FRAME_STAGES','KP_ATOM_PACKING','B3_PROFILE','B3_TOUCH','KP_SAMPLE_OUT'}&br['env'].keys():
        raise ValueError(f'{base}: expected clean program')
    if same_physics(stem,base)!=rec['trace_sha256'] or sha(stem.with_suffix('.readback'))!=rec['readback_sha256']:
        raise ValueError(f'{stem}: physics fingerprint changed')
    ns,_=times(stem)
    clean_ns,_=times(base)
    frames=census(stem.with_suffix('.calls.csv'))
    if prior:
        independent(prior,suffix,engine,frames)
    counts={name:tuple(sum(f[name][i] for f in frames) for i in range(3)) for name in TAGS}
    hits,cpu,meta=samples(stem,100*(2*r-1))
    return dict(rec=rec,counts=counts,hits=hits,cpu=cpu,meta=meta,ns=ns,clean_ns=clean_ns)


def report(raw,plain,prior,bins,out,unit_tables=None,batch_tables=None,ref=Path('research/refs/box3d')):
    out.mkdir(parents=True,exist_ok=True)
    images={p:sha(bins/p) for p in ENGINES}
    if json.loads((raw/'callsite.done').read_text())!=images:
        raise ValueError('unfinished or different images')
    runs={}
    addresses={p:set() for p in ENGINES}
    for scene in SCENES:
        for source in ENGINES:
            order=[]
            for r in ROUNDS:
                launches=[]
                for p in ENGINES:
                    key=(scene,source,r,p)
                    v=runs[key]=run_info(raw,plain,prior,*key[:2],p,r,images)
                    launches.append(v['rec'])
                    addresses[p].update(pc for _,pc in v['hits'] if isinstance(pc,int))
                order.append(launches)
            check_rotation(order)
    symbol={p:symbols(bins/p,addresses[p]) for p in ENGINES}
    groups,series,raw_counts,quality=defaultdict(dict),defaultdict(list),[],[]
    sites=defaultdict(Counter)
    for (scene,source,r,p),v in runs.items():
        totals=Counter()
        strict=Counter()
        for (tag,pc),count in v['hits'].items():
            totals[tag]+=count
            stack=symbol[p].get(pc,())
            core=next((name for _,_,name in stack if KERNEL[p].search(name)),None)
            if core:
                strict[tag]+=count
                sites[(scene,source,p,pc,core)][tag]+=count
        nall=sum(totals.values())
        cost=v['cpu']/nall
        missed=v['meta']['timer_overruns']
        quality.append((scene,source,r,p,v['cpu']/FRAMES/1e6,v['ns']/FRAMES/1e6,v['clean_ns']/FRAMES/1e6,
                        v['ns']/v['clean_ns'],nall,missed,v['meta']['signals_outside_step'],
                        sum(strict.values()),sum(strict[t] for t in ('gjk_discrete','gjk_ccd')),v['rec']['trace_sha256'],
                        v['rec']['readback_sha256']))
        for tag in TAGS:
            n,first,second=v['counts'][tag]
            nh=totals[tag]
            if n==0 and nh and tag!='outside':
                raise ValueError(f'tag with sampled time and zero calls: {scene}/{source}/{r}/{p}/{tag}')
            ms=cost*nh/FRAMES/1e6
            # Все overrun процесса считаем отсутствующими внутри шага; это консервативная поправка.
            lower=v['cpu']*nh/(nall+missed)/FRAMES/1e6
            upper=v['cpu']*(nh+missed)/(nall+missed)/FRAMES/1e6
            raw_counts.append((scene,source,r,p,tag,n/FRAMES,first/FRAMES,second/FRAMES,nh,strict[tag],ms,lower,upper,
                               cost*nh/n if n else ''))
            groups[scene,source,r,tag][p]=(n/FRAMES,ms)
            series[scene,source,p,tag].append((n/FRAMES,first/FRAMES,nh,ms,cost*nh/n if n else None))
    def save(name,head,rows):
        write_csv(out/('callsite-'+name+'.csv'),head.split(),rows)
    moving=[]
    for s in SCENES:
        candidates=[Path.home()/'CODE/kp-scenes'/(s+'.txt'),Path('build/remote/input')/(s+'.txt')]
        scene=next((f for f in candidates if f.is_file() and sha(f)==HULL_SCENES[s]),None)
        if scene is not None:
            for q in ENGINES:
                moving.append((s,q,*pose_changes(raw/f'{s}-{q}.kpstate',scene)))
    save('input-motion','scene tape transitions dynamic_bodies dynamic_parts changed_author_transforms changed_part_owners',moving)
    save('samples','scene tape round engine tag calls_frame first_frame second_frame samples named_gjk_samples '
         'cpu_ms_frame lost_lower_ms lost_upper_ms ns_per_call',raw_counts)
    save('integrity','scene tape round engine cpu_ms_frame sampled_wall_ms_frame clean_wall_ms_frame wall_ratio samples overruns '
         'outside_step named_gjk_samples named_gjk_discrete_or_ccd trace_sha readback_sha',quality)
    summary=[]
    for (s,source,p,tag),group in series.items():
        if len(set(row[0:2] for row in group))!=1:
            raise ValueError(f'{s}/{source}/{p}/{tag}: nonrepeating call exposure')
        costs=[t[4] for t in group]
        summary.append((s,source,p,tag,*group[0][:2],sum(t[2] for t in group),
                        *interval([t[3] for t in group]),*(interval(costs) if all(c is not None for c in costs) else ('','',''))))
    save('intervals','scene tape engine tag calls_frame first_frame hits cpu_ms low_ms high_ms ns_per_call low_ns high_ns',summary)
    site_rows=[]
    for (s,source,p,pc,symbol_name),counts in sorted(sites.items()):
        left=sum(n for tag,n in counts.items() if tag not in QUERY_TAGS)
        site_rows.append((s,source,p,hex(pc),symbol_name,counts['gjk_discrete'],counts['gjk_ccd'],counts['gjk_other'],left))
    save('gjk-rip','scene tape engine relative_pc symbol discrete_hits ccd_hits other_gjk_hits outside_gjk_hits',site_rows)
    deltas=defaultdict(list)
    for (s,source,r,tag),values in groups.items():
        if tag not in QUERY_TAGS:
            continue
        (kn,kt),(bn,bt)=[values[p] for p in ENGINES]
        row=(kt-bt,None,None,kt if not bn else -bt)
        if kn and bn:
            kc,bc=kt/kn,bt/bn
            row=(kt-bt,(kn-bn)*bc,kn*(kc-bc),0.0)
            if abs(row[0]-row[1]-row[2])>1e-12:
                raise ValueError(f'count/price balance does not close: {s}/{source}/{r}/{tag}')
        deltas[s,source,tag].append(row)
    ds=[]
    for key,rows in deltas.items():
        vals=[x for col in zip(*rows) for x in (interval(col) if all(v is not None for v in col) else ('','',''))]
        ds.append((*key,*vals))
    save('delta','scene tape tag delta_ms low_ms high_ms from_n_ms low_n high_n from_c_ms low_c high_c '
         'one_sided_ms low_one_sided high_one_sided',ds)
    if unit_tables and batch_tables:
        from box3d_linux_callsite_coverage import report as coverage
        coverage(runs,symbol,unit_tables,batch_tables,ref,out,KERNEL)


if __name__=='__main__':
    a=argparse.ArgumentParser(description=__doc__)
    for arg in ('raw','bins','out'):
        a.add_argument(arg,type=Path)
    a.add_argument('--plain',type=Path)
    a.add_argument('--prior',type=Path,help='Signed batch/search count files for per-frame independent exposure validation')
    a.add_argument('--unit-tables',type=Path,help='pc-identity, pc-whole-units and search-detail CSV from the same tapes')
    a.add_argument('--batch-tables',type=Path,help='batch-integrity and batch-operations CSV from the same tapes')
    a.add_argument('--ref',type=Path,default=Path('research/refs/box3d'))
    p=a.parse_args()
    if bool(p.unit_tables)!=bool(p.batch_tables):
        a.error('--unit-tables and --batch-tables must be given together')
    report(p.raw,p.plain or p.raw,p.prior,p.bins,p.out,p.unit_tables,p.batch_tables,p.ref)
