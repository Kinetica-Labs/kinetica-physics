"""Проверка целостности рядов, сравнение P9 с P0. Только разбор уже полученных измерений."""
import csv
import json
from pathlib import Path
import sys
from report import read, score, WINDOW, STACKS
from measure import sha


def trace(path):
    return [json.loads(s) for s in (path/'log').read_text().splitlines() if s.startswith('{"frame":')]


def same_series(path,record):
    rows=trace(path)
    n=int(record['inputs']['env']['FRAMES'])
    assert [r['frame'] for r in rows]==list(range(n))
    json.dumps(rows,allow_nan=False)
    for file,digest in record['files'].items():
        if file not in ('poses','state'):
            assert sha(path/file)==digest
    return rows


def run(root,n,scene):
    paths=[root/'quality'/e/str(n)/scene for e in ('P9','B','P0','T2')]
    if not all((p/'done.json').exists() for p in paths[:2]):
        return
    if not (paths[-1]/'done.json').exists():
        paths.pop()
    states=[read(p/'done.json') for p in paths]
    traces=[same_series(p,r) for p,r in zip(paths,states)]
    hashes=[r['inputs']['hashes'] for r in states]
    assert all(len({h[key] for h in hashes})==1 for key in hashes[0] if key.startswith('kp-scenes-canon/'))
    row=dict(scene=scene,steps=n,frames=len(traces[0]))
    for folder,r,seq,e in zip(paths,states,traces,['P9','B','P0','T2']):
        row[e+'_fall']=next((x['frame'] for x in seq if x['tilt_deg']>=45),-1) if scene in STACKS else ''
        row[e+'_fastest']=r['fastest']
        row[e+'_away']=r['away']
        if scene in WINDOW:
            row[e+'_peak_frame']=r['peak_frame']
            row[e+'_quaternion_error']=max(float(r['abs_q_error']) for r in csv.DictReader((folder/'depth.csv').open()))
    for variant,i in [('B',1),('P0',2),('T2',3)]:
        if i>=len(states):
            continue
        left,right=states[0],states[i]
        if scene in WINDOW:
            values=[(k,left[k],right[k]) for k in ('peak','mean')]
        else:
            values=[(f+'_'+k,left[f][k],right[f][k]) for f in ('f599','last') for k in ('away_mm','tilt_deg')]
        for name,a,b in values:
            row['P9_'+name]=a
            row[variant+'_'+name]=b
        row['loss_'+variant]=sum(a>(1.1 if i==1 else 1)*b for _,a,b in values)
    if len(states)>=3:
        row['first_trace_difference']=next((i for i,(a,b) in enumerate(zip(traces[0],traces[2])) if a!=b),-1)
        for key in ('counts.csv','poses'):
            if key in states[0]['files']:
                row['same_'+key]=int(states[0]['files'][key]==states[2]['files'][key])
    if len(states)==4:
        row['first_difference_T2']=next((i for i,(a,b) in enumerate(zip(traces[0],traces[3])) if a!=b),-1)
        for key in ('counts.csv','poses'):
            if key in states[0]['files']:
                row['same_T2_'+key]=int(states[0]['files'][key]==states[3]['files'][key])
    times=score(root,'P9',n,scene)
    if times:
        for name,seq in zip(['median','p99','max'],times):
            for label,x in zip(('mean','lo','hi'),seq):
                row[name+'_'+label]=x
        for i,e in [(0,'P9'),(1,'B'),(3,'T2')][:3 if len(states)==4 else 2]:
            for rep in range(1,6):
                d=root/'time'/'P9'/str(n)/scene/str(rep)/e
                rec=read(d/'done.json')
                assert same_series(d,rec)==traces[i][:600]
                h=rec['inputs']['hashes']
                assert all(v==hashes[i][k] for k,v in h.items())
    return row


def summary(root):
    data=[run(root,n,s) for n in (32,4) for s in WINDOW+STACKS]
    data=[row for row in data if row]
    if not data:
        return
    with (root.parent/'physics.csv').open('w') as out:
        writer=csv.DictWriter(out,fieldnames=list(dict.fromkeys(k for r in data for k in r)))
        writer.writeheader()
        writer.writerows(data)
    for n in (32,4):
        rows=[r for r in data if r['steps']==n]
        if not rows:
            continue
        print(n,'полных',sum('median_hi' in r for r in rows),'точность',len(rows),
              'нарушения B',sum(r['loss_B'] for r in rows),'P0',sum(r.get('loss_P0',0) for r in rows))
        for r in rows:
            if r.get('first_trace_difference',-1)>=0 or r.get('same_poses',1)!=1:
                print(r['scene'],'первый кадр',r['first_trace_difference'],'позы',r.get('same_poses'),r['loss_P0'])
        print('наклон от 45°',[(r['scene'],r['P9_fall'],r['B_fall']) for r in rows if r['P9_fall']!='' and r['P9_fall']>=0])


if __name__=='__main__':
    summary(Path(sys.argv[1]))
