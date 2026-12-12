"""Сопоставить все 1200/600 строк и побайтовые позы окон, без замера времени."""
from pathlib import Path
import json
import subprocess
import sys
from measure import ROOT, WINDOW, STACKS, inputs, sha


def check(engine, ref, scene):
    origin = ROOT/'quality'/ref/'32'/scene
    target = ROOT/'identity'/engine/scene
    target.mkdir(parents=True, exist_ok=True)
    spec = inputs(engine,scene,32,target,False)
    with (target/'log').open('wb') as out:
        subprocess.run(['taskset','-c','10']+spec['cmd'],env=spec['env'],stdout=out,check=True,timeout=1800)
    def trace(directory):
        return [line for line in (directory/'log').read_bytes().splitlines() if line.startswith(b'{"frame":')]
    a,b = trace(origin), trace(target)
    assert len(a) == len(b) == int(spec['env']['FRAMES'])
    files = ['counts.csv'] + (['poses'] if scene in WINDOW else [])
    hashes = {f:[sha(origin/f),sha(target/f)] for f in files}
    ok = a==b and all(x==y for x,y in hashes.values())
    result = dict(ref=ref,engine=engine,inputs=spec,files=hashes,frames=len(a),ok=ok,
                  differences=sum(x!=y for x,y in zip(a,b)))
    (target/'result.json').write_text(json.dumps(result))
    print(scene,ok,flush=True)
    return ok


if __name__ == '__main__':
    raise SystemExit(not all([check(*sys.argv[1:],s) for s in WINDOW+STACKS]))
