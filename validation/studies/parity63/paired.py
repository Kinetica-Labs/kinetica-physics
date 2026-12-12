"""Разбор троек в порядке T2, P9, B и обратном. Работает на сохранённых данных."""
import csv
import math
from pathlib import Path
import statistics as st
import sys
from report import read, interval, number, WINDOW, STACKS
from series import text
from measure import sha


def quantiles(file):
    with file.open() as stream:
        rows=list(csv.reader(stream))
    assert [int(i) for i,_ in rows]==list(range(600))
    values=sorted(float(t) for _,t in rows)
    assert all(math.isfinite(t) and t>0 for t in values)
    return [values[i] for i in (300,594,599)]


def summary(path, scene, n):
    runs=[]
    for r in range(1,6):
        order=['T2','P9','B']
        folders={e:path/str(r)/e for e in order}
        if not all((p/'done.json').exists() for p in folders.values()):
            return
        triple={e:read(p/'done.json') for e,p in folders.items()}
        if r%2==0:
            order.reverse()
        for e,f in zip(order,order[1:]):
            assert triple[e]['end']<=triple[f]['start']
        for e,m in triple.items():
            assert not m['dirty'] and max(m['before'])<25 and m['during'][1]<25
            assert sha(folders[e]/'ms')==m['files']['ms']
            assert quantiles(folders[e]/'ms')==m['ms']
            scene_path='kp-scenes-canon/'+scene+'.txt'
            for key in (scene_path,scene_path+'.tol'):
                assert m['inputs']['hashes'][key]==triple['B']['inputs']['hashes'][key]
            if runs:
                assert m['inputs']['hashes']==runs[0][e]['inputs']['hashes']
        runs.append(triple)
    row=dict(steps=n,scene=scene)
    for a,b in [('P9','T2'),('P9','B'),('T2','B')]:
        for i,name in enumerate(['median','p99','max']):
            v=[r[a]['ms'][i]/r[b]['ms'][i] for r in runs]
            key=a+'_'+b+'_'+name
            for j,x in enumerate(v,1):
                row[key+'_'+str(j)]=x
            for suffix,value in zip(['mean','lo','hi'],interval(v)):
                row[key+'_'+suffix]=value
            row[key]=text(v)
    return row


def compare(path):
    rows=[]
    for n in (32,4):
        data=[summary(path/'time'/'P9'/str(n)/s,s,n) for s in WINDOW+STACKS]
        data=[r for r in data if r]
        rows.extend(data)
        if not data:
            continue
        print(f'\n### Поиск P9 относительно T2 при {n} подшагах\n')
        print('| Сцена | P9/T2 медиана | p99 | Максимум | T2/B медиана |')
        print('|---|---:|---:|---:|---:|')
        for r in sorted(data,key=lambda x:-x['P9_T2_median_hi']):
            print('| '+' | '.join(r[k] for k in ('scene','P9_T2_median','P9_T2_p99','P9_T2_max','T2_B_median'))+' |')
        for pair in ('P9_T2','P9_B','T2_B'):
            print('\n'+pair.replace('_','/')+', сцен '+str(len(data))+'.')
            for k in ('median','p99','max'):
                key=pair+'_'+k
                win=sum(r[key+'_hi']<=1 for r in data)
                loss=sum(r[key+'_lo']>1 for r in data)
                g=st.geometric_mean(r[key+'_mean'] for r in data)
                print(f'{k} — среднее геометрическое {number(g,4)}, верх ≤1 у {win}, низ >1 у {loss}.')
    if rows:
        with (path.parent/'paired.csv').open('w') as stream:
            writer=csv.DictWriter(stream,fieldnames=list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)


if __name__=='__main__':
    compare(Path(sys.argv[1]))
