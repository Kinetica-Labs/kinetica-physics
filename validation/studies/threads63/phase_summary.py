"""Время стадий в копиях исходников с часами. Сборка с SolverTask считает ожидание ведущего."""
import csv
import json
import re
import statistics
import sys
from pathlib import Path

ROOT = Path('raw')/sys.argv[1]
FIXED = ('world','gaps','tree','leaves','sort','blocks','merge','slots','compact','color')


def kinetica(folder, frames, calls):
    with (folder/'phases.csv').open() as f:
        rows = [{k:int(v) for k,v in row.items()} for row in csv.DictReader(f)]
    assert [r['step'] for r in rows] == list(range(frames*calls))
    keys = list(rows[0])
    phases = keys[1:keys.index('wait_sum')]
    totals = {k:sum(r[k] for r in rows) for k in keys}
    wall = sum(totals[k] for k in phases)
    serial = sum(totals[k] for k in FIXED)
    # В старом архиве у сцен без параллельного цвета и сдвиг был последовательным.
    if not (ROOT/'solver-task').exists():
        serial += sum(r['solve'] for r in rows if not r['parallel'])
    result = {k:totals[k]/frames/1e6 for k in phases}
    result.update(total=wall/frames/1e6, wait_sum=totals['wait_sum']/frames/1e6,
                  serial_observed=serial/wall, batches=totals['batches'], chain=totals['chain'],
                  longest=max(r['longest'] for r in rows), parallel=totals['parallel'], mixed=totals['mixed'])
    if (ROOT/'solver-task').exists():
        result['wait_main']=result.pop('wait_sum')
    return result


def box(folder,calls):
    lines = (folder/'log').read_text().splitlines()
    stages = [line.split('Box3D', 1)[1] for line in lines if line.startswith('стадия Box3D ')]
    result = {}
    for line in stages:
        name, ms = re.fullmatch(r'\s*(.*?)\s+([\d.]+) мс на кадр',line).groups()
        result[name] = calls*float(ms)
    assert result
    return result


def table(engine, samples):
    if not samples:
        return
    with (ROOT/(engine+'-phases.csv')).open('w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(['scene','n','rounds',*next(iter(samples.values()))[0]])
        for (scene,n), values in sorted(samples.items()):
            writer.writerow([scene,n,len(values),*(statistics.median(r[k] for r in values) for k in values[0])])


def main():
    data = {'P':{},'B':{}}
    for ok in ROOT.glob('*/*/*/*/ok'):
        folder = ok.parent / ok.read_text().strip()
        meta = json.loads((folder/'run.json').read_text())
        scene,n,cycle,engine = meta['key']
        assert n in (1,8) and cycle in (1,2,3)
        assert max(meta['background'][c+d] for c in meta['cpus'] for d in (0,12))<=25
        calls = 8 if scene in ('pyramid1000','rain1000') else 1
        row = kinetica(folder, meta['frames'], calls) if engine=='P' else box(folder,calls)
        data[engine].setdefault((scene,n),[]).append(row)
    for engine, samples in data.items():
        if (ROOT/'done').exists():
            assert len(samples) == 12 and all(len(group) == 3 for group in samples.values())
        table(engine,samples)
        print(engine,sum(map(len,samples.values())))


if __name__ == '__main__':
    main()
