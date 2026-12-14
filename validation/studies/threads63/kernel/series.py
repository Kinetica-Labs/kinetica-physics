"""Один таймер. Профиль N=1 или пять чередований M/B при N=1/8/12."""
import hashlib
import json
from pathlib import Path
import signal
import sys

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import measure as m

detail = sys.argv[2]=='stages'
scenes = ('rain1000','pyramid1000','bench14','stack-pyr385') if detail else m.SCENES
original = m.settings


def settings(scene, engine, n, out):
    cmd, env, frames = original(scene, engine, n, out)
    if detail:
        cmd[0] = {'bin/probe':'bin/detailM','bin/probe-equal':'bin/detail-equal','bin/Btime':'bin/detailB'}[cmd[0]]
        if engine == 'B':
            env['B3_PROFILE']='1'
    return cmd, env, frames


def values(out, scene, engine, count):
    if scene not in m.STRESS:
        return plain(out,scene,engine,count)
    # Отпечаток M сверяется с независимым verify новой сборки той же стадии.
    times = plain(out,scene,'B',count)
    name = 'raw/full/Btime-'+scene+'.csv' if engine=='B' else 'raw/base/'+scene+'.csv'
    if engine=='M':
        name = m.ROOT/'check'/('1-'+scene+'.csv')
    expected = Path(name).read_text().strip().split(',')[-1]
    last = [r for r in (out/'log').read_text().splitlines() if r[0:1].isdigit()][-1]
    assert last.split(',')[-1] == expected, (out,last,expected)
    return times


plain = m.values
m.settings = settings
m.values = values


def plan():
    engines = ('P','B') if detail else ('M','B')
    for cycle in range(1,4 if detail else 6):
        for scene in scenes:
            for n in ((1,) if detail else (1,8,12)):
                for engine in engines if cycle%2 else engines[::-1]:
                    yield scene,n,cycle,engine


def main():
    signal.signal(signal.SIGCONT,m.resume)
    m.ROOT.mkdir(parents=True, exist_ok=True)
    (m.ROOT/'adaptive').touch()
    bins = {settings(s,e,n,m.ROOT)[0][0] for s,n,i,e in plan()}
    hashes={f:hashlib.sha256(Path(f).read_bytes()).hexdigest() for f in sorted(bins)}
    saved=m.ROOT/'binaries.json'
    if saved.exists():
        assert hashes==json.loads(saved.read_text())
    saved.write_text(json.dumps(hashes,indent=2))
    todo = [k for k in plan() if not m.ROOT.joinpath(*map(str,k),'ok').exists()]
    while todo:
        k,cpus,b,load,window = m.ready(todo)
        m.record(k,cpus,b,load,window)
        if m.ROOT.joinpath(*map(str,k),'ok').exists():
            todo.remove(k)
    (m.ROOT/'done').touch()


if __name__=='__main__':
    main()
