"""Часы стадий на ленте начальных состояний и счётчики свободной эволюции."""
import csv
import fcntl
import json
from pathlib import Path
import signal
import sys
import subprocess
import os
import time
from measure import ROOT, execute, inputs, sha, resume


def capture_only(cmd,env,path):
    start = time.time_ns()
    with (path/"log").open("wb") as f, (path/"err").open("wb") as g:
        subprocess.run(["taskset","-c","10"]+cmd,env=env,stdout=f,stderr=g,timeout=1800,check=True)
    return dict(start=start,end=time.time_ns(),cpu=10,dirty=False,timing=False)


def run(engine, scene, label, replay, lock):
    capture = ROOT / 'atoms' / scene / 'natural' / 'B' / 'state'
    path = ROOT / os.getenv('RUN_GROUP','atoms') / scene / label / engine
    axes = os.getenv("RUN_GROUP") == "axes"
    spec = inputs("P1" if axes else engine,scene,32,path,True)
    cmd, env = spec['cmd'],spec['env']
    del env['FRAME_TIMES_OUT']
    order = os.getenv('RUN_GROUP') == 'order'
    fine = axes or order or os.getenv('RUN_GROUP') in ('fine','fine9')
    cmd[0] = ('bin/fine-' if fine else 'bin/diag-') + engine
    if axes:
        cmd[0] = 'bin/probe5'
        env['P5'] = str(['control','keep','wide'].index(engine))
    if fine:
        env['PARITY_DETAIL'] = str(path/'detail.csv')
    env['KP_ATOM_CLOCK'] = str(path/'clock.csv')
    env['PARITY_STAGES'] = str(path/'stages.csv')
    env['KP_ATOM_BODIES'] = str(path/'bodies')
    env['KP_ATOM_REPLAY' if replay else 'KP_ATOM_CAPTURE'] = str(capture if replay else path/'state')
    stamp = [sha(cmd[0]), sha(capture) if replay else None, spec]
    done = path / 'done.json'
    if done.exists():
        assert json.loads(done.read_text())['stamp'] == stamp
        return
    while True:
        if path.exists():
            path.rename(path.with_name(path.name+'.partial-'+str(time.time_ns())))
        path.mkdir(parents=True)
        meta = execute(cmd,env,path,lock,True) if replay and not os.getenv("NO_CLOCK") else capture_only(cmd,env,path)
        (path/'run.json').write_text(json.dumps(meta))
        if meta['dirty']:
            continue
        rows = list(csv.DictReader((path/'clock.csv').open()))
        counts = list(csv.DictReader((path/'stages.csv').open()))
        for data in [rows,counts]:
            assert [int(r['frame']) for r in data] == list(range(600))
        err = [max(float(r[k]) for r in rows) for k in list(rows[0])[3:]]
        assert all(0 <= x <= lim for x,lim in zip(err,[2e-5,2e-6,2e-4,2e-4])), err
        if fine:
            ref = ROOT/('control9' if engine=='P9' else 'atoms')/scene/'1'/('P1' if axes else 'P0' if order else engine)
            assert sha(path/'log') == sha(ref/'log') or [s for s in (path/'log').read_text().splitlines()
                if s.startswith('{"frame":')] == [s for s in (ref/'log').read_text().splitlines() if s.startswith('{"frame":')]
            def events(d):
                return [line.split(',')[:7 if order else 8] for line in (d/'stages.csv').read_text().splitlines()]
            assert events(path)==events(ref)
        if not replay:
            clean = ROOT/'quality'/{'P2':'P1','P4':'P0','P6':'P0'}.get(engine,engine)/'32'/scene/'log'
            trace = lambda p: [s for s in p.read_text().splitlines() if s.startswith('{"frame":')]
            assert trace(path/'log') == trace(clean)[:600]
        meta.update(stamp=stamp,errors=err,files={f.name:sha(f) for f in path.iterdir()})
        tmp = path/'result.tmp'
        tmp.write_text(json.dumps(meta,allow_nan=False))
        tmp.replace(done)
        print(path,err,flush=True)
        return


def main(engines):
    signal.signal(signal.SIGCONT,resume)
    with (ROOT/'cpu8.lock').open('a') as lock:
        for label in (["natural"] if os.getenv("CAPTURE_ONLY") else (["1"] if os.getenv("NO_CLOCK") else ["1","2","3","4","5"])):
            for scene in ['heap-64','stack-pyr385-j']:
                if label != 'natural' and not os.getenv("NO_CLOCK"): fcntl.flock(lock,fcntl.LOCK_EX)
                order = engines if label in ['natural','1','3','5'] else reversed(engines)
                for e in order:
                    run(e,scene,label,label != 'natural',lock)
                fcntl.flock(lock,fcntl.LOCK_UN)


if __name__ == '__main__':
    main(sys.argv[1:])
