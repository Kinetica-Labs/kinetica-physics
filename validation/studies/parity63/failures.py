"""На каком кадре окончательно нарушена граница, и что тогда наблюдалось."""
import csv
import json
import sys
from pathlib import Path
from evidence import trace
from report import read, number, WINDOW, STACKS


def violations(root,n):
    print(f'\n### Пиковое перекрытие и первый срыв, {n} подшага\n')
    print('| Сцена | Предельный пик, мм | Первый кадр за границей | Глубина, мм | Тела | Части | Кадр пика M / B |')
    print('|---|---:|---:|---:|---|---|---:|')
    for scene in WINDOW:
        paths=[root/'quality'/e/str(n)/scene for e in ('P9','B')]
        if not all((p/'done.json').exists() for p in paths):
            continue
        a,b=[read(p/'done.json') for p in paths]
        edge=1.10*b['peak']
        with (paths[0]/'depth.csv').open() as f:
            rows=[x for x in csv.DictReader(f) if float(x['depth_mm'])>edge]
        if rows:
            f=rows[0]
            values=[f['frame'],number(float(f['depth_mm']),4),f['body_a']+' / '+f['body_b'],
                    f['part_a']+' / '+f['part_b']]
        else:
            values=['—']*4
        print('| '+scene+' | '+number(edge,4)+' | '+' | '.join(values)+f" | {a['peak_frame']} / {b['peak_frame']} |")
    print('\n| Стопка | Первый наклон ≥45°, M / B | Макс. скорость, м/с | Макс. уход, мм | Макс. просадка, мм |')
    print('|---|---:|---:|---:|---:|')
    for scene in STACKS:
        paths=[root/'quality'/e/str(n)/scene for e in ('P9','B')]
        if not all((p/'done.json').exists() for p in paths):
            continue
        rows=[trace(p) for p in paths]
        assert all(len(r)==1200 for r in rows)
        fall=[next((str(v['frame']) for v in r if v['tilt_deg']>=45),'—') for r in rows]
        def pair(k):
            return ' / '.join(number(max(v[k] for v in r),4) for r in rows)
        print('| '+scene+' | '+' / '.join(fall)+' | '+' | '.join(pair(k) for k in ('fastest_m_s','away_mm','drop_mm'))+' |')


def visible(root):
    prior=read(root.parent/'equal.json')['physical']
    folder=root/'K8'
    print('\n### Дополнительные критерии видимой физики при 32 подшагах\n')
    print('У окна приведены M и K для пика и среднего в мм. У стопок показаны уход в мм и наклон в градусах на кадре 1199. '
          'Критерии окна — пик ≤5 мм и среднее ≤2 K. Для семи обычных стопок допустимы K + 0,5 мм и K + 0,02°. '
          'Обе высокие колонны выделены отдельно. Источник K — логи K8 от codex-addons63, все пики и оба среза сверены с d971ad1.\n')
    print('| Сцена | Пик или уход, M / K | Среднее или наклон, M / K | Прошли обе границы |')
    print('|---|---:|---:|---|')
    for scene in WINDOW+STACKS:
        path=root/'quality'/'P9'/'32'/scene/'done.json'
        if not path.exists():
            continue
        m=read(path)
        if scene in WINDOW:
            with (folder/f'overlap-{scene}-K.log').open() as f:
                a=[float(t['depth_mm']) for t in csv.DictReader(f)]
            assert len(a)==600 and max(a)==prior[scene]['K']['peak']
            x,y=(m['peak'],max(a)),(m['mean'],sum(a)/len(a))
            ok=x[0]<=5 and y[0]<=2*y[1]
        else:
            t=[json.loads(l) for l in (folder/f'r1-{scene}-K.log').read_text().splitlines() if l.startswith('{"frame":')]
            assert len(t)==1200
            assert [[t[i]['away_mm'],t[i]['tilt_deg']] for i in (599,1199)]==prior[scene]['K']['at']
            x,y=[(m['last'][k],t[-1][k]) for k in ('away_mm','tilt_deg')]
            ok=x[0]<=x[1]+0.5 and y[0]<=y[1]+0.02
        value='отдельно' if scene.startswith('column400') else ('да' if ok else 'нет')
        cells=[' / '.join(number(v,4) for v in pair) for pair in (x,y)]
        print('| '+scene+' | '+' | '.join(cells)+' | '+value+' |')


def standard(root):
    files=[root/'verification9'/('standard-'+mode+'.jsonl') for mode in ('M','K')]
    files+=[root/'standard-T2-by-tails63.jsonl']
    if not all(f.exists() for f in files):
        return
    data=[[read_row(line) for line in f.read_text().splitlines()] for f in files]
    if any(len(series)!=21 for series in data):
        return
    print('\n### Стандартные сцены, отдельная проверка\n')
    print('| Сцена | Явный M | Штатный K | Совпадение с явным T2 без времени | Перекрытие M / K, мм | Наблюдение в M |')
    print('|---|---|---|---|---:|---|')
    pairs=sorted(zip(*data),key=lambda triple:triple[0]['ok'])
    for a,b,c in pairs:
        assert a['scene']==b['scene']==c['scene']
        depths=' / '.join(number(d['overlap_m']*1000,4) for d in (a,b))
        verdict=a['verdict'].replace('|','/').replace(':',' —') or '—'
        status=' | '.join('да' if ok else 'нет' for ok in (a['ok'],b['ok'],a==c))
        print('| '+a['scene']+' | '+status+' | '+depths+' | '+verdict+' |')


def read_row(s):
    return {k:v for k,v in json.loads(s).items() if k not in ('slowest_ms','ms_per_frame')}


if __name__=='__main__':
    folder=Path(sys.argv[1])
    for count in (32,4):
        violations(folder,count)
    visible(folder)
    standard(folder)
