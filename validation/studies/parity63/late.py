"""Один и тот же фрагмент траектории для сравнения числа запросов."""
import csv
import json
from pathlib import Path
from statistics import mean, median
import sys
from report import number


def counts(d):
    with (d/'stages.csv').open() as stream:
        rows=[{k:int(row[k]) for k in ('frame','fast','discrete','continuous','patches','rows')}
              for row in csv.DictReader(stream)]
    assert [r['frame'] for r in rows]==list(range(600))
    return rows


def ledger(root):
    names=['P0','P9','B']
    paths=[root/g/'heap-64' for g in ('atoms','fine9','fine9')]
    states=set()
    print('### Кадры 400–599 на heap-64 при 32 подшагах\n')
    print('| Вход | Шаг | Быстрых, среднее | Медиана | Максимум | GJK дискретный | GJK непрерывный | Площадки | Строки |')
    print('|---|---|---:|---:|---:|---:|---:|---:|---:|')
    for mode in ('Лента B','Свободный'):
        for e,d in zip(names,paths):
            if mode=='Лента B':
                dirs=[d/str(i)/e for i in range(1,6)]
                for path in dirs:
                    states.add(json.loads((path/'done.json').read_text())['stamp'][1])
                rows=counts(dirs[0])
                assert all(counts(p)==rows for p in dirs[1:])
            else:
                path=d/'natural'/e if e=='P0' else root/'stages8'/'32'/'heap-64'/e
                rows=counts(path)
            part=rows[400:]
            fast=[r['fast'] for r in part]
            values=[mean(fast),median(fast),max(fast)]
            values.extend(mean(r[k] for r in part) for k in ('discrete','continuous','patches','rows'))
            print('| '+mode+' | '+e+' | '+' | '.join(number(x,3) for x in values)+' |')
    assert len(states)==1 and None not in states


if __name__=='__main__':
    ledger(Path(sys.argv[1]))
