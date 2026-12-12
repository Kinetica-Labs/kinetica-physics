"""Свободное движение в копиях с частными часами. Выбор номеров из чистых запусков P9."""
import csv
import fcntl
import json
import math
import os
from pathlib import Path
import signal
import statistics as st
import sys
import time
import measure as m
from natural import save
from report import number
from tails import hardest

INPUTS=[(4,'heap-64'),(4,'editor-scene'),(32,'editor-scene')]


def run_pair(n,scene,i,e,lock):
    path=m.ROOT/'hot'/str(n)/scene/str(i)/e
    ref=m.ROOT/'time'/'P9'/str(n)/scene/'1'/e
    spec=m.inputs(e,scene,n,path,True)
    del spec['env']['FRAME_TIMES_OUT']
    spec['cmd'][0]='bin/fine-'+e
    spec['hashes'][spec['cmd'][0]]=m.sha(spec['cmd'][0])
    for k,name in [('KP_ATOM_CLOCK','clock.csv'),('KP_ATOM_BODIES','bodies'),
                   ('PARITY_STAGES','stages.csv'),('PARITY_DETAIL','detail.csv')]:
        spec['env'][k]=str(path/name)
    spec['env']['KP_ATOM_CAPTURE']=os.devnull
    if (path/'done.json').exists():
        assert json.loads((path/'done.json').read_text())['inputs']==spec
    else:
        save(path,spec,lock)
    def trace(d):
        return [v for v in (d/'log').read_bytes().splitlines() if v.startswith(b'{"frame":')]
    assert len(trace(path))==600 and trace(path)==trace(ref)
    print(path,flush=True)


def record():
    signal.signal(signal.SIGCONT,m.resume)
    deadline=time.monotonic()+7200
    while not all((m.ROOT/(name+'.done')).exists() for name in ('stages9','time9')):
        if time.monotonic()>deadline:
            raise TimeoutError('нет завершения основных часов')
        time.sleep(12)
    with (m.ROOT/'cpu8.lock').open('a') as lock:
        for n,s in INPUTS:
            for i in range(1,6):
                fcntl.flock(lock,fcntl.LOCK_EX)
                for e in (['P9','B'] if i%2 else ['B','P9']):
                    run_pair(n,s,i,e,lock)
                fcntl.flock(lock,fcntl.LOCK_UN)


def price(path,indices):
    with (path/'detail.csv').open() as f:
        rows=[{k:int(v) for k,v in row.items()} for row in csv.DictReader(f)]
    assert [r['frame'] for r in rows]==list(range(600))
    chosen=[rows[i] for i in indices]
    a={'fresh':st.mean(r['fresh'] for r in chosen)}
    for part in ('faces','edges','clip','tree'):
        def ns(row):
            time_ns=row[part+'_ns']-row['clock_ns']*row[part+'_n']
            if part=='clip' and path.name=='B':
                time_ns-=row['reduce_ns']+row['clock_ns']*row['reduce_n']
            return time_ns
        a[part]=st.mean(map(ns,chosen))*1e-6
    a['total']=a['faces']+a['edges']+a['clip']
    return a


def table(root):
    print('### Свободное движение с частными часами SAT\n')
    print('| Сцена | Подшагов | Кадров | Запросов P9 / B | Грани | Рёбра | Срез | Разность суммы, мс с ДИ | Дерево P9 |')
    print('|---|---:|---:|---:|---:|---:|---:|---:|---:|')
    for n,s in INPUTS:
        base=root/'hot'/str(n)/s
        ids=hardest(root/'time'/'P9'/str(n)/s)
        for indices in (ids,range(600)):
            data=[[price(base/str(i)/e,indices) for i in range(1,6)] for e in ('P9','B')]
            def pair(k):
                return ' / '.join(number(st.mean(r[k] for r in seq),4) for seq in data)
            diff=[a['total']-b['total'] for a,b in zip(*data)]
            mean=st.mean(diff)
            band=2.776*st.stdev(diff)/math.sqrt(5)
            cells=[s,str(n),str(len(indices))]+[pair(k) for k in ('fresh','faces','edges','clip')]
            cells+=[number(mean,4)+' ['+number(mean-band,4)+'…'+number(mean+band,4)+']']
            cells.append(number(st.mean(row['tree'] for row in data[0]),4))
            print('| '+' | '.join(cells)+' |')


if __name__=='__main__':
    table(Path(sys.argv[1])) if len(sys.argv)>1 else record()
