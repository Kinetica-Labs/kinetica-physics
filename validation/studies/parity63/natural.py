"""Отдельные часы стадий, на исходных сценах без восстановления состояний."""
import csv
import fcntl
import json
import os
import signal
import time
import measure as m


def save(path, spec, lock):
    while True:
        if path.exists():
            path.rename(path.with_name(path.name+'.partial-'+str(time.time_ns())))
        path.mkdir(parents=True)
        info=m.execute(spec['cmd'],spec['env'],path,lock,True)
        (path/'run.json').write_text(json.dumps(info))
        if info['dirty']:
            continue
        for table in ('stages.csv','clock.csv'):
            with (path/table).open() as f:
                assert [int(r['frame']) for r in csv.DictReader(f)]==list(range(600))
        info.update(inputs=spec,files={p.name:m.sha(p) for p in path.iterdir()})
        tmp=path/'result.tmp'
        tmp.write_text(json.dumps(info,allow_nan=False))
        tmp.replace(path/'done.json')
        return


def run(scene,steps,e,lock,path=None):
    path=path or m.ROOT/'stages8'/str(steps)/scene/e
    control=m.ROOT/'time'/'P9'/str(steps)/scene/'1'/e
    spec=m.inputs(e,scene,steps,path,True)
    del spec['env']['FRAME_TIMES_OUT']
    spec['cmd'][0]='bin/diag-'+e
    spec['hashes'][spec['cmd'][0]]=m.sha(spec['cmd'][0])
    for key,file in [('KP_ATOM_CLOCK','clock.csv'),('KP_ATOM_BODIES','bodies'),('PARITY_STAGES','stages.csv')]:
        spec['env'][key]=str(path/file)
    spec['env']['KP_ATOM_CAPTURE']=os.devnull
    done=path/'done.json'
    if done.exists():
        assert json.loads(done.read_text())['inputs']==spec
    else:
        save(path,spec,lock)
    def trace(base):
        return [s for s in (base/'log').read_bytes().splitlines() if s.startswith(b'{"frame":')]
    assert len(trace(path))==600 and trace(path)==trace(control)
    print(path,flush=True)


if __name__=='__main__':
    signal.signal(signal.SIGCONT,m.resume)
    with (m.ROOT/'cpu8.lock').open('a') as lock:
        for substeps in [32,4]:
            for i,scene in enumerate(m.WINDOW+m.STACKS):
                parent=m.ROOT/'time'/'P9'/str(substeps)/scene/'1'
                while not all((parent/e/'done.json').exists() for e in ('P9','B')):
                    time.sleep(12)
                fcntl.flock(lock,fcntl.LOCK_EX)
                for e in (('B','P9') if i%2 else ('P9','B')):
                    run(scene,substeps,e,lock)
                fcntl.flock(lock,fcntl.LOCK_UN)
