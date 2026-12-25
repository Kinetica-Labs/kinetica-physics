"""Разбор сохранённых пяти пар и диагностических серий, без запуска приборов."""
import csv
import json
from pathlib import Path
import statistics as st
import sys

from detail import stats
from report import interval, read, stages, number, STAGES, WINDOW, STACKS
from measure import sha


def text(ratios):
    mean,lo,hi=interval(ratios)
    return f'{number(mean)} [{number(lo)}…{number(hi)}]'


def metrics(root, labels):
    def select(key):
        rows=[read(d/e/'done.json') for d in labels for e in key]
        assert all(not r['dirty'] and max(r['before'])<25 and r['during'][1]<25 for r in rows)
        return [[row['ms'][i]/base['ms'][i] for row,base in zip(rows[0::2],rows[1::2])] for i in range(3)]
    for key in [(root,'P0'),(root,'B')]:
        yield ' | '.join(text(r) for r in select(key))


def clean(folder):
    print('### Контрольные тройки при 32 подшагах\n')
    print('| Сцена | Отношение | Медиана | p99 | Макс. |')
    print('|---|---|---|---|---|')
    for scene in ['heap-64','stack-pyr385-j']:
        for group in ['P1','P6','T1']:
            reps=[folder/'time'/group/'32'/scene/str(i) for i in range(1,6)]
            if not all((d/e/'done.json').exists() for d in reps for e in ['P0',group,'B']):
                continue
            for base,row in zip(['P0','B'],metrics(group,reps)):
                print(f'| {scene} | {group}/{base} | {row} |')


def prototype(folder,group,engine,steps,scenes):
    rows=[]
    for scene in scenes:
        reps=[folder/group/scene/str(i) for i in range(1,6)]
        if not all((d/e/'done.json').exists() for d in reps for e in [engine,'P9']):
            continue
        pairs=[tuple(read(d/e/'done.json')['ms'] for e in [engine,'P9']) for d in reps]
        rows.append('| '+scene+' | '+' | '.join(text([a[i]/b[i] for a,b in pairs]) for i in range(3))+' |')
    if rows:
        print(f'\n### {engine}/P9, {steps} подшага\n')
        print('| Сцена | Медиана | p99 | Макс. |')
        print('|---|---:|---:|---:|')
        print('\n'.join(rows))


def records(path):
    with (path/'clock.csv').open() as f:
        values=[float(r['step_ms']) for r in csv.DictReader(f)]
    assert len(values)==600
    return sorted(values)[300]


def diagnostic(folder):
    print('\n### Пять пар на входе B\n')
    print('| Сцена | Опыт | Поиск | Медиана шага | Частный этап | Цена этапа | Вызовов в кадре, опыт / основа |')
    print('|---|---|---|---|---|---|---|')
    trials=[('copy','P4','P0',''),('axes','keep','control','faces'),
            ('axes','wide','control','faces'),('order','P8','P6','tree')]
    for scene in ['heap-64','stack-pyr385-j']:
        for group,a,b,name in trials:
            dirs=[folder/group/scene/str(i) for i in range(1,6)]
            if not all((d/e/'done.json').exists() for d in dirs for e in [a,b]):
                continue
            search=text([stages(d/a)['search']/stages(d/b)['search'] for d in dirs])
            step=text([records(d/a)/records(d/b) for d in dirs])
            extra='— | — | —'
            if name:
                x,y=[[stats([d/e]) for d in dirs] for e in [a,b]]
                cost=text([u[name]/v[name] for u,v in zip(x,y)])
                counts=' / '.join(number(st.mean(u[name+'_n'] for u in seq),2) for seq in (x,y))
                extra=f'{name} | {cost} | {counts}'
            print(f'| {scene} | {a}/{b} | {search} | {step} | {extra} |')


def atoms(folder, n):
    for scene in WINDOW+STACKS:
        base=folder/'stages8'/str(n)/scene
        if not all((base/e/'done.json').exists() for e in ('P9','B')):
            continue
        a,b=[stages(base/e) for e in ('P9','B')]
        yield ledger(a,b,n,scene)


def ledger(a,b,n,scene):
    delta=a['step_ms']-b['step_ms']
    time=sum(a[k]-b[k] for k,_ in STAGES)
    cover=[100*sum(r[k] for k,_ in STAGES)/r['step_ms'] for r in [a,b]]
    closure=100*(1-abs(delta-time)/abs(delta)) if delta else 0
    data=dict(steps=n,scene=scene,ms_M=a['step_ms'],ms_B=b['step_ms'],delta=delta,
              residual=delta-time,cover_M=cover[0],cover_B=cover[1],closure=closure)
    for k,unit in STAGES:
        factor=n if k in ('integrate','solve') else 1
        u,v=a[unit]*factor,b[unit]*factor
        assert u>0 and v>0
        cn=(u-v)*b[k]/v
        cp=u*(a[k]/u-b[k]/v)
        data.update({k+'_n':cn,k+'_c':cp,k+'_diff':cn+cp})
    return data


def decomposition(folder):
    rows=[r for n in (32,4) for r in atoms(folder,n)]
    if not rows:
        return
    with (folder.parent/'stages.csv').open('w') as out:
        writer=csv.DictWriter(out,fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    for n in (32,4):
        t=[r for r in rows if r['steps']==n]
        if not t:
            continue
        print(f'\n### Стадии P9−B, {n} подшага\n')
        print('| Сцена | Δ мс | Число | Цена | Остаток | Покрытие M / B, % | Доля Δ, % | Наибольшая потеря, мс |')
        print('|---|---:|---:|---:|---:|---:|---:|---|')
        for r in sorted(t,key=lambda z:-z['delta']):
            count=sum(r[k+'_n'] for k,_ in STAGES)
            price=sum(r[k+'_c'] for k,_ in STAGES)
            worst,k=max((r[k+'_diff'],k) for k,_ in STAGES)
            hit=f'{k} {number(worst,4)}' if worst>0 else '—'
            cells=[number(f,4) for f in [r['delta'],count,price,r['residual']]]
            cells+=[number(r['cover_M'],2)+' / '+number(r['cover_B'],2),number(r['closure'],2),hit]
            print('| '+r['scene']+' | '+' | '.join(cells)+' |')
        weighted=100*(1-sum(abs(r['residual']) for r in t)/sum(abs(r['delta']) for r in t))
        print(f"\nПорог 90% пройден у {sum(r['closure']>=90 for r in t)} из {len(t)}. "
              f"Покрытие суммы абсолютных разностей {number(weighted,2)}%.")


def accepted(folder):
    files=[]
    for group in ('time','atoms','fine','fine9','axes','order','copy','stages8','gaps4','owners','hot','residual'):
        for fn in sorted((folder/group).rglob('done.json')):
            if '.partial-' in str(fn):
                continue
            r=read(fn)
            if r['cpu']!=8:
                continue
            assert not r['dirty'] and max(r['before'])<25 and r['during'][1]<25, fn
            for name,digest in r['files'].items():
                if name not in ('state','poses'):
                    assert sha(fn.parent/name)==digest, fn
            files.append([r['start'],r['end'],str(fn.parent.relative_to(folder)),*r['before'],
                          r['during'][1],r['load'],r['after']])
    files.sort()
    assert all(a[1]<=b[0] for a,b in zip(files,files[1:]))
    with (folder.parent/'accepted.csv').open('w') as f:
        csv.writer(f).writerows([['start_ns','end_ns','series','pre8','pre20','ht','load','after'],*files])
    if files:
        print(f"\nЧисло учтённых запусков — {len(files)} на CPU8, наибольшая занятость CPU20 "
              f"{number(max(r[5] for r in files),2)}%, нагрузка до {number(max(r[6] for r in files),2)}.")


if __name__=='__main__':
    raw=Path(sys.argv[1])
    clean(raw)
    prototype(raw,'gaps4','P10',4,['stack-pyr385-j','heap-64'])
    prototype(raw,'owners','P11',32,['editor-scene','heap-64'])
    diagnostic(raw)
    decomposition(raw)
    accepted(raw)
