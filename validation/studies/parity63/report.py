"""Разбор сохранённых измерений. Не запускает движки."""
import csv
import json
import math
import statistics as st
import sys
from pathlib import Path

from measure import WINDOW, STACKS

STAGES = [('search','candidates'), ('prepare','patches'), ('integrate','bodies'),
          ('solve','patches'), ('store','bodies')]
NAMES = ['поиск', 'подготовка', 'движение', 'импульсы', 'завершение']


def read(path):
    return json.loads(path.read_text())


def interval(values):
    assert len(values) == 5 and all(math.isfinite(v) and v > 0 for v in values)
    mean = st.mean(values)
    band = 2.776 * st.stdev(values) / math.sqrt(5)
    return mean, mean-band, mean+band


def score(folder, variant, n, scene):
    if variant == 'P0':
        if n != 32:
            return
        old = read(folder.parent/'equal.json')['time'][scene]
        return [interval(old[k]['MB']['values']) for k in ('median','p99','maximum')]
    root = folder/'time'/variant/str(n)/scene
    triples = []
    for r in range(1,6):
        files = [root/str(r)/key/'done.json' for key in (variant,'B')]
        if not all(f.exists() for f in files):
            return
        m,b = map(read,files)
        assert all(not x['dirty'] and max(x['before'])<=25 and x['during'][1]<=25 for x in [m,b])
        assert (m['end'] <= b['start'] if r%2 else b['end'] <= m['start'])
        triples.append([x/y for x,y in zip(m['ms'],b['ms'])])
    return [interval(v) for v in zip(*triples)]


def physics(folder, variant, n, scene):
    files = [folder/'quality'/key/str(n)/scene/'done.json' for key in [variant,'B']]
    if not all(f.exists() for f in files):
        return []
    m,b = map(read,files)
    if scene in WINDOW:
        return [(m[k],b[k]) for k in ['peak','mean']]
    return [(m[f][k],b[f][k]) for f in ['f599','last'] for k in ['away_mm','tilt_deg']]


def number(v, digits=3):
    return f'{v:.{digits}f}'.replace('.',',')


def table(folder, variant, n):
    result = []
    for scene in WINDOW+STACKS:
        q = physics(folder,variant,n,scene)
        t = score(folder,variant,n,scene)
        speed = '— | — | —'
        if t:
            median,lower,upper = map(number,t[0])
            speed = f'{median} [{lower}…{upper}] | {number(t[1][0])} | {number(t[2][0])}'
        values = [f'{number(x,4)} / {number(y,4)}' for x,y in q]
        if scene in STACKS:
            values = [', '.join(values[:2]),', '.join(values[2:])]
        detail = ' | '.join(values) if q else '— | —'
        reasons = []
        if t and t[0][2]>1:
            reasons.append('время')
        if scene.startswith('column') and q and max(q[1][0],q[3][0])>90:
            reasons.append('падение')
        if q and any(x>1.1*y for x,y in q):
            reasons.append('глубина' if scene in WINDOW else 'стопка')
        if not t or not q:
            reasons.append('неполно')
        loss = ', '.join(reasons) or '—'
        row = f'| {scene} | {speed} | {detail} | {loss} |'
        result.append((t,q,row))
    title = 'P0, исторические часы d971ad1' if variant == 'P0' else variant
    print(f'\n### {title} и B при {n} подшагах\n')
    print('| Сцена | Медиана и ДИ | p99 | Макс. | Пик или 599 | Среднее или 1199 | Потери |')
    print('|---|---:|---:|---:|---:|---:|---|')
    def losses(entry):
        t,q,_=entry
        upper=t[0][2] if t else 0
        fall=len(q)==4 and max(q[1][0],q[3][0])>90
        return upper>1 or fall or any(x>1.1*y for x,y in q), upper
    for _,_,row in sorted(result,key=losses,reverse=True):
        print(row)
    times = [t for t,_,_ in result if t]
    print(f'\nПолных строк времени {len(times)}/16, верхняя граница ≤1 у {sum(t[0][2]<=1 for t in times)}.')
    if len(times)==16:
        g = [number(st.geometric_mean(t[k][0] for t in times)) for k in range(3)]
        print(f'Средние геометрические медианы, p99 и максимума равны {g[0]}, {g[1]} и {g[2]}.')
    for count,scenes in [(2,result[:7]), (4,result[7:])]:
        done = [q for _,q,_ in scenes if q]
        fails = [sum(q[k][0]>1.10*q[k][1] for q in done) for k in range(count)]
        keys=['пик','среднее'] if count==2 else ['уход 599','наклон 599','уход 1199','наклон 1199']
        print(f'Число превышений по выборке из {len(done)} сцен — '+', '.join(f'{k} {v}' for k,v in zip(keys,fails))+'.')


def stages(path):
    def average(filename):
        with (path/filename).open() as f:
            rows = list(csv.DictReader(f))
        assert len(rows) == 600
        return {k:st.mean(float(a[k]) for a in rows) for k in rows[0]}
    a = average('stages.csv')
    a.update(average('clock.csv'))
    a['bodies'] = int((path/'bodies').read_text())
    return a


def decompose(folder, scene, variant):
    pairs = []
    for rep in range(1,6):
        d = folder/('fine9' if variant=='P9' else 'atoms')/scene/str(rep)
        if not all((d/e/'done.json').exists() for e in [variant,'B']):
            return
        a,b = stages(d/variant), stages(d/'B')
        n,c = [],[]
        for k,unit in STAGES:
            weight = 32 if k in ('integrate','solve') else 1
            u,v = a[unit]*weight,b[unit]*weight
            n.append((u-v)*b[k]/v)
            c.append(u*(a[k]/u-b[k]/v))
        pairs.append((a,b,n,c))
    avg = lambda i,k: st.mean(x[i][k] for x in pairs)
    delta = avg(0,'step_ms')-avg(1,'step_ms')
    tot = [sum(avg(i,k) for k,_ in STAGES) for i in range(2)]
    coverage = [100*tot[i]/avg(i,'step_ms') for i in range(2)]
    closure = 100*(1-abs(delta-tot[0]+tot[1])/abs(delta)) if delta else None
    print(f'\n### {scene}, {variant} и B на общей ленте\n')
    print('| Стадия | M, мс | B, мс | Вклад числа, мс | Вклад цены, мс |')
    print('|---|---:|---:|---:|---:|')
    for j,(k,_) in enumerate(STAGES):
        values = [avg(0,k),avg(1,k),avg(2,j),avg(3,j)]
        print('| '+NAMES[j]+' | '+' | '.join(number(v,4) for v in values)+' |')
    print('\nВесь шаг '+number(avg(0,'step_ms'))+' и '+number(avg(1,'step_ms'))+' мс. '
          +'Разность '+number(delta)+' мс. Покрытие по программам '
          +number(coverage[0],2)+'% и '+number(coverage[1],2)+'%.')
    if closure is not None:
        print('Доля объяснённой разности после вычитания абсолютного остатка '+number(closure,2)+'%.')
    print('Кандидаты, восстановленные пары, площадки, строки, быстрые тела и вызовы GJK двух видов за кадр — '
          +', '.join(number(avg(0,k),2)+' / '+number(avg(1,k),2)
                     for k in ('candidates','recovered','patches','rows','fast','discrete','continuous'))+'.')


if __name__ == '__main__':
    raw = Path(sys.argv[1])
    for v,n in [('P9',32),('P9',4),('P1',32),('P1',4),('P0',32)]:
        table(raw,v,n)
    for s in ('heap-64','stack-pyr385-j'):
        for v in ('P9','P1','P0'):
            decompose(raw,s,v)
