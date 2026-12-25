"""Оценка по критическому пути на heap-64 при равной цене всех пачек одного кадра."""
import csv
import hashlib
import json
from pathlib import Path
import signal
import sys

import measure
from summary import write_csv

root=measure.ROOT
plan=[('heap-64',1,i,'P') for i in (1,2,3)]
original=measure.settings


def settings(*args):
    cmd,env,count=original(*args)
    cmd[0]='bin/chain'
    return cmd,env,count


def mark(key):
    return root.joinpath(*map(str,key),'ok')


def run():
    assert (root/'checked').exists()
    expected=(root/'sha256').read_text().split()[0]
    assert expected==hashlib.sha256(Path('bin/chain').read_bytes()).hexdigest()
    measure.settings=settings
    signal.signal(signal.SIGCONT,measure.resume)
    for key in plan:
        while not mark(key).exists():
            measure.record(*measure.ready([key]))
    (root/'done').touch()


def results():
    for key in plan:
        ok=mark(key)
        folder=ok.parent / ok.read_text().strip()
        r=json.loads((folder/'run.json').read_text())
        assert tuple(r['key'])==key and r['cpus']==[7] and not r['resumed']
        assert max(r['background'][i] for i in (7,19))<=25
        with (folder/'phases.csv').open() as f:
            rows=[{k:int(v) for k,v in row.items()} for row in csv.DictReader(f)]
        assert [row['step'] for row in rows]==list(range(600))
        fields=list(rows[0])
        stages=fields[1:fields.index('wait_sum')]
        total=sum(row[k] for row in rows for k in stages)
        passes=sum(row['solve'] for row in rows)
        # Модель для одного кадра. Все проходы используют одну упаковку.
        contacts=0
        for row in rows:
            assert 0<=row['chain']<=row['batches']
            fraction=max(1/8,row['chain']/max(1,row['batches']))
            contacts+=row['solve']*fraction
        best=(total-passes)/8+contacts
        yield key[2],1,r['sibling'],total/6e8,passes/6e8,passes/total,8,best/6e8,total/best,total/best/8


if __name__=='__main__':
    assert root==Path('raw/chain')
    if sys.argv[2]=='run':
        run()
    write_csv('result.csv','cycle measured_n ht total_ms passes_ms share model_n model_ms speed efficiency',results())
