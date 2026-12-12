"""Стенд Ubuntu. Время только CPU9, без нагрузки HT21. Запуск из ~/CODE/kinetica-float63."""
from pathlib import Path
import fcntl
import hashlib
import json
import os
import re
import subprocess
import sys
import time


SCENES = ("stack-pyr140 stack-pyr285 stack-pyr385 stack-pyr385-j stack-towers200 stack-towers200-j "
          "column100 column400 column400-j editor-scene editor-bounded heap-8 heap-27 heap-64 heapb-27 heapb-64").split()
STACK = SCENES[:9] + ["column400@2048"]
RUNS = SCENES + STACK[-1:]
LABELS = ("медиана","99 %","наибольший","среднее")
def sha(p):
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()

def load():
    data = []
    for line in Path('/proc/stat').read_text().splitlines():
        cpu,*fields = line.split()
        if cpu in ('cpu9','cpu21'):
            t = list(map(int,fields[:8]))
            data.append((sum(t),t[3]+t[4]))
    assert len(data)==2
    return data

def usage(a,b):
    return [round(100*(1-(j-i)/(y-x)),3) if y>x else 100 for (x,i),(y,j) in zip(a,b)]

def idle(out, key):
    # Одна секундная проба перед программой. При занятости следующий опрос через минуту.
    while True:
        a = load()
        time.sleep(1)
        b = load()
        pct = usage(a, b)
        load1 = os.getloadavg()[0]
        now = time.time_ns()
        with (out / 'load.jsonl').open('a') as f:
            print(json.dumps([now, key, pct]), file=f)
        with (out / 'system.jsonl').open('a') as f:
            print(json.dumps([now, key, load1]), file=f)
        if max(pct) <= 25 and load1 < 12:
            return b, pct, load1
        time.sleep(59)


def busy(row):
    return row['during'][1] > 25 or row['load_after'] >= 12


def execute(cmd, env, log, err, fd, affinity):
    with log.open('wb') as f, err.open('wb') as g:
        start = time.time_ns()
        with subprocess.Popen(cmd, stdout=f, stderr=g, env=env, pass_fds=(fd,),
                              preexec_fn=lambda: os.sched_setaffinity(0, affinity)) as proc:
            mask = sorted(os.sched_getaffinity(proc.pid))
            try:
                status = proc.wait(timeout=1200)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()
                raise
    assert mask == sorted(affinity) and status == 0
    return start, time.time_ns(), mask, status


def job(out, key, s, e, frames, mode, fd):
    exe='bin/'+e
    name,_,limit=s.partition('@')
    scene=Path.home()/'CODE/kp-scenes'/(name+'.txt')
    cmd=[exe]+(['32','240','480'] if e=='B' else ['realtime','8'])
    if limit and e!='B': cmd+=['--direct-rows='+limit]
    env=dict(EDITOR_SCENE=str(scene),FRAMES=str(frames),TRACE='1',KP_THREADS='1',LC_ALL='C',PATH=os.defpath)
    if mode=='window': env['KP_OVERLAP']='1'
    if mode=='stages': env['KP_FRAME_STAGES']=str(out/(key+'.csv'))
    params=dict(cmd=cmd,env=env,exe=sha(exe),scene=sha(scene))
    log,meta,err=[out/(key+'.'+ext) for ext in ('log','json','err')]
    if meta.exists():
        row=json.loads(meta.read_text())
        assert row['params']==params and row['log']==sha(log) and row['err']==sha(err)
        if mode == 'stages':
            assert row['csv'] == sha(out / (key + '.csv'))
        return row
    for p in (log,err):
        if p.exists(): p.rename(p.with_suffix(p.suffix+'.partial'+str(time.time_ns())))
    timed = mode in ('time', 'stages')
    a, before, load_before = idle(out, key) if timed else (None, None, None)
    affinity = {9} if timed else {10, 11, 22, 23}
    start, end, mask, status = execute(cmd, env, log, err, fd, affinity)
    during = usage(a, load()) if timed else [None, None]
    load_after = os.getloadavg()[0] if timed else None
    assert sha(exe) == params['exe'] and sha(scene) == params['scene'], key
    lines=log.read_text().splitlines()
    trace=[l for l in lines if l.startswith('{"frame":')]
    assert [json.loads(t)['frame'] for t in trace]==list(range(frames)),key
    timing,=[l for l in lines if l.startswith('кадр, мс:')]
    ms={l:float(re.search(re.escape(l)+r'\s+([\d.]+)',timing)[1]) for l in LABELS}
    row=dict(params=params,start=start,end=end,mask=mask,status=status,before=before,during=during,
             log=sha(log),err=sha(err),ms=ms,trace=hashlib.sha256(('\n'.join(trace)+'\n').encode()).hexdigest())
    if timed:
        row.update(load_before=load_before, load_after=load_after)
    if mode == 'stages':
        row['csv'] = sha(out / (key + '.csv'))
    tmp=meta.with_suffix('.tmp')
    tmp.write_text(json.dumps(row,ensure_ascii=False)+'\n')
    tmp.replace(meta)
    print(time.strftime('%H:%M:%S'),key,during,timing,flush=True)
    return row


def schedule(out,fd,mode,engines,*scenes):
    if mode in ('time','stages'):
        for r in range(1,6):
            order=scenes or RUNS
            for j in range(len(order)):
                i=(j+3*(r-1))%len(order)
                s=order[i]
                for attempt in range(5):
                    sequence = engines if (r+i) % 2 else engines[::-1]
                    rows = [job(out, f'r{r}-{s}-{a}-{attempt}', s, a, 600, mode, fd) for a in sequence]
                    if not any(map(busy, rows)):
                        break
                else: print('HT21 BUSY',s,r,flush=True)
    else:
        for s in (scenes or (SCENES[-7:] if mode=='window' else STACK)):
            for e in (engines if engines.isalpha() else [engines]):
                job(out,s+'-'+e,s,e,600 if mode=='window' else 1200,mode,fd)

if __name__=='__main__':
    tag=sys.argv[1]
    out=Path('raw')/tag
    out.mkdir(parents=True,exist_ok=True)
    os.sched_setaffinity(0,{10})
    lock = 'bench' if sys.argv[2] in ('time', 'stages') else 'answers'
    with open('bin/' + lock + '.lock', 'a') as guard:
        fcntl.flock(guard,fcntl.LOCK_EX)
        schedule(out,guard.fileno(),*sys.argv[2:])
        (out/('DONE-'+sys.argv[3])).write_text(' '.join(sys.argv)+'\n')
