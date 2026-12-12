"""Минимальные входы по двум позам. Первая потеря по пику и кадр максимума."""
import csv
import json
from pathlib import Path
import subprocess
import time
from measure import ROOT, WINDOW, sha


def replay(n,scene):
    base=ROOT/'quality'
    a=base/'P9'/str(n)/scene
    b=base/'B'/str(n)/scene
    while not (a/'done.json').exists():
        if time.monotonic()>=deadline:
            raise TimeoutError(scene)
        time.sleep(10)
    m,ref=[json.loads((p/'done.json').read_text()) for p in (a,b)]
    source=Path(m['inputs']['env']['EDITOR_SCENE'])
    for f in (source,Path(str(source)+'.tol')):
        assert m['inputs']['hashes'][str(f)]==ref['inputs']['hashes'][str(f)]==sha(f)
    assert sha(a/'poses')==m['files']['poses']
    with (a/'depth.csv').open() as f:
        depth=list(csv.DictReader(f))
    first=next((i for i,r in enumerate(depth) if float(r['depth_mm'])>1.1*ref['peak']),None)
    frames={m['peak_frame']}
    if first is not None:
        frames.add(first)
    poses=(a/'poses').read_text().splitlines()
    records=[]
    for frame in sorted(frames):
        pair=[depth[frame][k] for k in ('body_a','body_b','part_a','part_b')]
        for i in (frame-1,frame):
            if i<0:
                continue
            row=poses[i].split()
            xyz=[v for j in map(int,pair[:2]) for v in row[j*7:j*7+7]]
            assert len(xyz)==14
            records.append(' '.join([str(i)]+pair+xyz))
    dest=ROOT/'pairs'/str(n)
    dest.mkdir(parents=True,exist_ok=True)
    path=dest/(scene+'.input')
    path.write_text('\n'.join(records)+'\n')
    with path.open() as f,(dest/(scene+'.csv')).open('w') as out:
        subprocess.run(['bin/landing-P9',str(source)],stdin=f,stdout=out,check=True)
    print(n,scene,first,m['peak_frame'],flush=True)


if __name__=='__main__':
    deadline=time.monotonic()+7200
    for steps in (32,4):
        for name in WINDOW:
            replay(steps,name)
