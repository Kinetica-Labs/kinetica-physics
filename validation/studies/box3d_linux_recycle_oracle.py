"""Match every failed fresh K manifold that would recycle to real Box3D solver rows on the same KPSTATE1."""
import argparse
from collections import Counter
import csv
from dataclasses import asdict, dataclass
import hashlib
import json
import math
from pathlib import Path
import tarfile


SCENES=('heap-64','heapb-64')
SOURCES=('box','ours')
KEY=('frame','body_a','body_b','part_a','part_b')


@dataclass
class Event:
    raw:int
    veto:str
    recovered_rows:int
    recovered_gap_mm:float
    native_rows:int=0
    native_gap_mm:float=None
    previous_native_rows:int=0
    previous_native_gap_mm:float=None


def members(path,names,consume):
    remaining=set(names)
    if path.is_dir():
        for name in names:
            with (path/name).open('rb') as file: consume(name,file)
        return
    with tarfile.open(path,'r|gz') as archive:
        for m in archive:
            if m.name in remaining:
                consume(m.name,archive.extractfile(m))
                remaining.remove(m.name)
            if not remaining: break
    if remaining: raise ValueError(f'{path}: missing {remaining}')


def lines(file,digest):
    for line in file:
        digest.update(line)
        yield line.decode('ascii')


def selected(file):
    events={}
    digest=hashlib.sha256()
    for r in csv.DictReader(lines(file,digest)):
        if int(r['actual_rows']) or r['counterfactual']!='pass': continue
        key=tuple(int(r[k]) for k in KEY)
        rows,gap=int(r['recovered_rows']),float(r['recovered_min_gap_mm'])
        if key in events or not 1<=rows<=4 or not math.isfinite(gap) or r['actual_veto'] not in ('fast_a','fast_b','fast_both'):
            raise ValueError(f'invalid counterfactual event {key}')
        events[key]=Event(int(r['actual_raw']),r['actual_veto'],rows,gap)
    return events,digest.hexdigest()


def native(file,events):
    digest=hashlib.sha256()
    stream=iter(lines(file,digest))
    header=next(stream).strip().split(',')
    if header[:8]!=[*KEY,'rows','deepest_feature','min_gap_m']:
        raise ValueError('unexpected Box3D solver key schema')
    interested={k[0] for k in events}|{k[0]-1 for k in events}
    last=-1
    for line in stream:
        fields=line.split(',',8)
        frame=int(fields[0])
        if not last<=frame<600: raise ValueError('invalid or unordered Box3D frame')
        last=frame
        if frame not in interested: continue
        pair=tuple(map(int,fields[1:5]))
        now,following=events.get((frame,*pair)),events.get((frame+1,*pair))
        if now is None and following is None: continue
        rows,gap=int(fields[5]),1000*float(fields[7])
        if not 1<=rows<=4 or not math.isfinite(gap): raise ValueError('invalid Box3D manifold')
        if now is not None:
            if now.native_rows: raise ValueError('duplicate Box3D current slot')
            now.native_rows,now.native_gap_mm=rows,gap
        if following is not None:
            if following.previous_native_rows: raise ValueError('duplicate Box3D previous slot')
            following.previous_native_rows,following.previous_native_gap_mm=rows,gap
    if last!=599: raise ValueError('expected 600-frame heap trace')
    return digest.hexdigest()


def sign(x):
    return (x>0)-(x<0)


def summarize(scene,events):
    cohorts={}; witnesses={}
    for cohort in ('actual_empty','actual_without_rows'):
        for band in ('all','within_20_1_mm','negative'):
            counts=Counter(events=0,no_native_rows=0,native_same_sign=0,native_different_sign=0,
                           same_row_count=0,same_count_and_sign=0,native_negative=0,previous_native_rows_present=0)
            cohorts[cohort,band]=counts
    for key,e in sorted(events.items()):
        c='actual_empty' if e.raw==0 else 'actual_without_rows'
        same=e.native_rows>0 and sign(e.recovered_gap_mm)==sign(e.native_gap_mm)
        nmatch=e.native_rows==e.recovered_rows
        label='no_native_rows' if e.native_rows==0 else 'native_same_sign' if same else 'native_different_sign'
        row=dict(key=key,**asdict(e))
        for group in ('all',label):
            old=witnesses.get((c,group))
            if old is None or e.recovered_gap_mm<old['recovered_gap_mm']: witnesses[c,group]=row
        for band,use in [('all',True),('within_20_1_mm',e.recovered_gap_mm<=20.1),('negative',e.recovered_gap_mm<0)]:
            if not use: continue
            n=cohorts[c,band]; n['events']+=1; n[label]+=1
            n['same_row_count']+=nmatch
            n['same_count_and_sign']+=nmatch and same
            n['native_negative']+=e.native_rows>0 and e.native_gap_mm<0
            n['previous_native_rows_present']+=e.previous_native_rows>0
    output=[]
    for (actual,band),n in cohorts.items():
        if n['events']!=sum(n[k] for k in ('no_native_rows','native_same_sign','native_different_sign')):
            raise ValueError('non-disjoint result')
        output.append(dict(scene_input=scene,actual=actual,band=band,**n))
    return output,{'/'.join(k):v for k,v in witnesses.items()}


def write_csv(path,rows):
    with path.open('w',newline='') as out:
        writer=csv.DictWriter(out,fieldnames=rows[0].keys())
        writer.writeheader(); writer.writerows(rows)


def reduce(args):
    names={f'{s}-{v}.whatif.csv':(s,v) for s in SCENES for v in SOURCES}
    receipts={f'{s}-{v}.json':(s,v) for s in SCENES for v in SOURCES}
    targets,digests,kin,inputs={},{},{},{}
    def read_kin(name,file):
        if name in names: targets[names[name]],digests[name]=selected(file)
        else: kin[receipts[name]]=json.load(file)
    members(args.whatif,sorted(set(names)|set(receipts)),read_kin)
    rows,examples=[],{}
    for s in SCENES:
        lookup={f'keys-{s}-{v}-box.keys':v for v in SOURCES}
        logs={f'keys-{s}-{v}-box.json':v for v in SOURCES}
        native_inputs={}
        def read_native(name,file):
            if name in logs:
                native_inputs[logs[name]]=json.load(file)['identity']
                return
            v=lookup[name]; events=targets[s,v]
            digests[name]=native(file,events)
            summary,witness=summarize(s+'-'+v,events)
            rows.extend(summary); examples[s+'-'+v]=witness
        archived=args.keys/f'keys-{s}.tar.gz'
        members(archived if archived.is_file() else args.keys,sorted(set(lookup)|set(logs)),read_native)
        for v in SOURCES:
            sample=kin[s,v]; k=sample['identity']; b=native_inputs[v]
            if any(k[j]!=b[j] for j in ('scene_sha256','input_sha256')) or b['env']['FRAMES']!='600':
                raise ValueError('mismatched scene, state or physics time')
            if digests[f'{s}-{v}.whatif.csv']!=sample['outputs']['whatif'] or sample['audit']['trace_lines_exact']!=600:
                raise ValueError('counterfactual file differs from the validated run')
            inputs[f'{s}-{v}']=dict(tape_sha256=k['input_sha256'],scene_sha256=k['scene_sha256'],
                                    kinetica_exe_sha256=k['exe_sha256'],box3d_exe_sha256=b['exe_sha256'])
    args.out.mkdir(parents=True,exist_ok=True)
    rows.sort(key=lambda r:(r['scene_input'],r['actual'],r['band']))
    write_csv(args.out/'recycle-oracle.csv',rows)
    text=json.dumps(dict(inputs=digests,matched_replay_inputs=inputs,examples=examples),sort_keys=True,indent=2,allow_nan=False)
    (args.out/'recycle-oracle.json').write_text(text+'\n')


if __name__=='__main__':
    cli=argparse.ArgumentParser(description=__doc__)
    for arg in ('whatif','keys','out'): cli.add_argument(arg,type=Path)
    reduce(cli.parse_args())
