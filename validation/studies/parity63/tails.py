"""Номера дорогих кадров из пяти чистых запусков. Разбор отдельного прохода с часами стадий."""
import csv
import statistics as st
import sys
from pathlib import Path
from report import STAGES, WINDOW, STACKS, number
from series import ledger


def hardest(folder):
    times=[]
    for i in range(1,6):
        with (folder/str(i)/'P9/ms').open() as f:
            t=[float(r[1]) for r in csv.reader(f)]
        assert len(t)==600
        times.append(t)
    medians=[st.median(row) for row in zip(*times)]
    return sorted(sorted(range(600),key=lambda i:-medians[i])[:8])


def selection(folder,indices):
    def rows(file):
        with (folder/file).open() as f:
            table=list(csv.DictReader(f))
        assert len(table)==600
        return {k:st.mean(float(table[j][k]) for j in indices) for k in table[0]}
    data=rows('stages.csv')
    data.update(rows('clock.csv'))
    data['bodies']=int((folder/'bodies').read_text())
    return data


def analyze(root,n,scene):
    clean=root/'time'/'P9'/str(n)/scene
    diag=root/'stages8'/str(n)/scene
    if not all((clean/str(i)/e/'done.json').exists() for i in range(1,6) for e in ('P9','B','T2')):
        return
    if not all((diag/e/'done.json').exists() for e in ('P9','B')):
        return
    ids=hardest(clean)
    a,b=[selection(diag/e,ids) for e in ('P9','B')]
    out=ledger(a,b,n,scene)
    out['indices']=' '.join(map(str,ids))
    for key in ['candidates','patches','rows','fast','discrete','continuous']:
        out[key+'_M'],out[key+'_B']=a[key],b[key]
    return out


def rows(root):
    data=[]
    for n in (32,4):
        table=[analyze(root,n,s) for s in WINDOW+STACKS]
        table=[r for r in table if r]
        if not table:
            continue
        data.extend(table)
        print(f'\n### Восемь дорогих кадров P9 при {n} подшагах\n')
        print('| Сцена | Номера кадров | Δ, мс | Поиск | Подготовка | Движение | Импульсы | Конец | Остаток |')
        print('|---|---|---:|---:|---:|---:|---:|---:|---:|')
        for r in sorted(table,key=lambda t:-t['delta']):
            parts=[r['delta']]+[r[k+'_diff'] for k,_ in STAGES]+[r['residual']]
            print('| '+r['scene']+' | '+r['indices']+' | '+' | '.join(number(x,4) for x in parts)+' |')
        coverage=100*(1-sum(abs(r['residual']) for r in table)/sum(abs(r['delta']) for r in table))
        print(f'\nСводная доля объяснённой разности на этих номерах {number(coverage,2)}%.')
    if data:
        with (root.parent/'tails.csv').open('w') as f:
            out=csv.DictWriter(f,fieldnames=list(data[0]))
            out.writeheader()
            out.writerows(data)


if __name__=='__main__':
    rows(Path(sys.argv[1]))
