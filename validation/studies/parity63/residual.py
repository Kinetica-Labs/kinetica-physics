"""Повтор пяти диагностических пар для всех строк с малым покрытием разности."""
import csv
import fcntl
import math
from pathlib import Path
import signal
import statistics as st
import sys
import time
import measure as m
from natural import run
from series import atoms, ledger
from report import stages, number


def selected(root):
    rows=list(atoms(root,4))
    assert len(rows)==16
    return [r['scene'] for r in rows if r['closure']<92]


def record():
    signal.signal(signal.SIGCONT,m.resume)
    deadline=time.monotonic()+7200
    while not (m.ROOT/'hot9.done').exists():
        if time.monotonic()>deadline:
            raise TimeoutError('нет метки hot9')
        time.sleep(6)
    with (m.ROOT/'cpu8.lock').open('a') as lock:
        for s in selected(m.ROOT):
            for i in range(1,6):
                fcntl.flock(lock,fcntl.LOCK_EX)
                for e in (['P9','B'] if i%2 else ['B','P9']):
                    run(s,4,e,lock,m.ROOT/'residual'/s/str(i)/e)
                fcntl.flock(lock,fcntl.LOCK_UN)


def analyze(root,s):
    def one(i):
        a,b=[stages(root/'residual'/s/str(i)/e) for e in ('P9','B')]
        return dict(ledger(a,b,4,s),rep=i)
    pairs=[one(i) for i in range(1,6)]
    delta=[r['delta'] for r in pairs]
    mean=st.mean(delta)
    half=2.776*st.stdev(delta)/math.sqrt(5)
    err=st.mean(abs(r['residual']) for r in pairs)
    cover=100*(1-sum(abs(r['residual']) for r in pairs)/sum(map(abs,delta)))
    both=min(min(r['cover_M'],r['cover_B']) for r in pairs)
    nums=[number(mean,5)+' ['+number(mean-half,5)+'…'+number(mean+half,5)+']',
          number(err,5),number(both,2),number(cover,2)]
    print('| '+s+' | '+' | '.join(nums)+' |')
    return pairs


def report(root):
    print('### Повтор при доле объяснённой разности ниже 92% на четырёх подшагах\n')
    print('На каждую затронутую строку — пять новых пар. Для Δ дан интервал среднего. '
          'Последний столбец использует суммы модулей невязок и разностей по пяти парам.\n')
    print('| Сцена | Δ, мс | Средний модуль невязки, мс | Мин. охват программы, % | Доля Δ, % |')
    print('|---|---:|---:|---:|---:|')
    data=[r for s in selected(root) for r in analyze(root,s)]
    with (root.parent/'residual.csv').open('w') as out:
        writer=csv.DictWriter(out,fieldnames=list(data[0]))
        writer.writeheader()
        writer.writerows(data)


if __name__=='__main__':
    report(Path(sys.argv[1])) if len(sys.argv)==2 else record()
