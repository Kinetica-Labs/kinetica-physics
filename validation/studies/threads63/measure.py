"""Попарные замеры, только после освобождения стенда. Из корня снимка на Linux."""
import csv
import hashlib
import json
import math
import os
from pathlib import Path
import resource
import select
import signal
import subprocess
import sys
import time

THREADS = (1, 2, 4, 8, 12)
SCENES = ('bench14', 'rain1000', 'pyramid1000', 'heap-64', 'editor-scene', 'stack-pyr385')
CPUS = (7, 6, 5, 4, 3, 2, 1, 0, 8, 9, 10, 11)
STRESS = ('rain1000', 'pyramid1000')
ROOT = Path('raw') / sys.argv[1]
RESUMED = False


def resume(*args):
    global RESUMED
    RESUMED = True


def read_cpu():
    rows = Path('/proc/stat').read_text().splitlines()
    cores = {}
    for line in rows:
        name, *fields = line.split()
        if name.startswith('cpu') and name[3:].isdigit():
            ticks = list(map(int, fields[:8]))
            cores[int(name[3:])] = (sum(ticks), sum(ticks[3:5]))
    return cores


def usage(before, after):
    return [round(100*(1-(after[c][1]-idle)/max(1,after[c][0]-total)), 2)
            for c,(total,idle) in sorted(before.items())]


def settings(scene, engine, n, out):
    env = dict(PATH=os.defpath, LC_ALL='C', KP_THREADS=str(n))
    b = engine == 'B'
    exe = {'B':'bin/Btime', 'M0':'bin/M0', 'M':'bin/M', 'P':'bin/probe', 'previous':'bin/previous'}[engine]
    if engine == 'P':
        env['PHASES_OUT'] = str(out/'phases.csv')
    args = [exe, '4', '30', '60'] if b else [exe, 'realtime', '4', '--box3d', '--hertz=30']
    if scene in STRESS:
        env.update(STRESS_SCENE=scene, STRESS_PASS='time')
        args = [exe,'1','7.5','15'] if b else [exe,'realtime','1','--box3d','--hertz=7.5']
        return args,env,120
    env.update(FRAME_TIMES_OUT=str(out/'ms.csv'))
    if scene == 'bench14':
        env.update(BENCH='14')
        return args,env,60
    spec = 'input/kp-scenes-canon/'+scene+'.txt'
    env.update(EDITOR_SCENE=spec, FRAMES='600')
    if not b:
        env.update(KP_TOLERANCES=spec+'.tol')
        args = [{'M0':'bin/equal0', 'M':'bin/equal', 'P':'bin/probe-equal', 'previous':'bin/previous-equal'}[engine],'time']
    return args,env,600


def values(out,scene,engine,count):
    if scene in STRESS:
        with (out/'log').open() as stream:
            rows = list(csv.DictReader(line for line in stream if line.startswith("frame,") or line[0].isdigit()))
        assert [int(r['frame']) for r in rows] == list(range(1,count+1))
        hashes = {r['final_hash'] for r in rows}
        assert len(hashes) == 1
        if engine!='B':
            expected = Path('raw/base/'+scene+'.csv').read_text().strip().split(',')[-1]
            assert hashes == {expected}, (hashes,expected)
        times = [float(r['step_us'])/1000 for r in rows]
    else:
        with (out/'ms.csv').open() as stream:
            rows = list(csv.reader(stream))
        assert [int(r[0]) for r in rows] == list(range(count))
        times = [float(r[1]) for r in rows]
    assert all(math.isfinite(t) and t>0 for t in times)
    return sorted(times)


def cpu_seconds():
    spent = resource.getrusage(resource.RUSAGE_CHILDREN)
    return spent.ru_utime + spent.ru_stime


def launch(cmd, env, out):
    with (out/'log').open('wb') as stdout, (out/'err').open('wb') as stderr:
        with subprocess.Popen(cmd, env=env, stdout=stdout, stderr=stderr) as child:
            # Ожидаем завершения без периодического опроса и добавки к времени процесса.
            fd = os.pidfd_open(child.pid)
            try:
                if not select.select([fd], [], [], 300)[0]:
                    child.kill()
                    raise subprocess.TimeoutExpired(cmd, 300)
            finally:
                os.close(fd)
            if child.wait():
                raise subprocess.CalledProcessError(child.returncode, cmd)


def record(key, cores, before, background, window):
    global RESUMED
    scene, n, cycle, engine = key
    path = ROOT / scene / str(n) / str(cycle) / engine
    path.mkdir(parents=True,exist_ok=True)
    out = path/str(time.time_ns())
    out.mkdir()
    args,env,count = settings(scene,engine,n,out)
    if engine=='B' and sys.argv[2]=='stages':
        env['B3_PROFILE']='1'
    checking = (ROOT/'checking').exists()
    cpu = cpu_seconds()
    start = time.time_ns()
    wall = time.monotonic()
    launch(['taskset','-c',','.join(map(str,cores)),*args], env, out)
    wall = time.monotonic()-wall
    end = time.time_ns()
    cpu = cpu_seconds()-cpu
    load = usage(before,read_cpu())
    times = values(out,scene,engine,count)
    stats = [times[count//2],times[99*count//100],times[-1]]
    result = dict(key=key, cpus=cores, argv=args, env=env, start=start, end=end, background=background, window=window,
                  during=load, resumed=RESUMED, p50=stats[0], p99=stats[1], maximum=stats[2], frames=count,
                  sibling=max(load[c+12] for c in cores), path=str(out), cpu_s=cpu, wall_s=wall, checking=checking)
    (out/'run.json').write_text(json.dumps(result)+'\n')
    print(*key,*(round(v,4) for v in stats),'HT',result['sibling'],flush=True)
    # Фон до старта — условие допуска. Помеха по HT во время опыта
    # остаётся в основной выборке и отмечается в отчёте.
    if RESUMED:
        return
    (path/'ok').write_text(out.name+'\n')


def sequence(pilot):
    for cycle in range(1,2 if pilot else 6):
        for scene in SCENES[:2] if pilot else SCENES:
            for n in (1,4,8) if pilot else (THREADS if cycle%2 else THREADS[::-1]):
                engines = ('M0','M','B') if n==1 else ('M','B')
                for engine in engines if cycle%2 else engines[::-1]:
                    yield scene,n,cycle,engine


def repeat():
    # Отдельная проверка после смены фона. В каждом круге сравниваем
    # один поток с восемью сразу на одной и той же сцене.
    for cycle in range(1,6):
        for scene in ('rain1000','pyramid1000','heap-64'):
            for n in ((1,8) if cycle%2 else (8,1)):
                for engine in (('M','B') if cycle%2 else ('B','M')):
                    yield scene,n,cycle,engine


def choose(todo, load):
    checking = (ROOT/'checking').exists()
    adaptive = (ROOT/'adaptive').exists()
    free = [c for c in CPUS if max(load[c],load[c+12])<=25 and (not checking or c<10)]
    for key in todo:
        cores=CPUS[:key[1]]
        if (key[1]==8 or (adaptive and key[1] in (2,4))) and len(free)>=key[1]:
            cores=tuple(free[:key[1]])
        if all(c in free for c in cores):
            return key,cores
    return None


def ready(todo):
    global RESUMED
    a=read_cpu()
    previous=a
    elapsed=0
    while todo:
        if (ROOT/'pause').exists():
            sys.exit('пауза')
        RESUMED=False
        time.sleep(1)
        elapsed+=1
        b=read_cpu()
        load=usage(a,b)
        second=usage(previous,b)
        previous=b
        with (ROOT/'load.jsonl').open('a') as log:
            print(json.dumps([time.time_ns(),load,os.getloadavg(),elapsed,second]),file=log)
        if RESUMED:
            a,elapsed=b,0
            continue
        for sample,window in ((second,1),(load,elapsed)):
            choice=choose(todo,sample)
            if choice:
                return *choice,b,sample,window
        if elapsed>=45:
            a,elapsed=b,0


def main():
    signal.signal(signal.SIGCONT,resume)
    ROOT.mkdir(parents=True,exist_ok=True)
    if sys.argv[2] not in ('pilot', 'full', 'stages', 'repeat'):
        raise SystemExit('ожидается pilot, stages, repeat или full')
    pilot = sys.argv[2]=='pilot'
    binaries = ['bin/M0','bin/M','bin/Btime'] + ([] if pilot else ['bin/equal','bin/equal0'])
    plan = sequence(pilot)
    if sys.argv[2]=='stages':
        binaries = ['bin/probe','bin/probe-equal','bin/Btime']
        plan = ((s,n,i,e) for i in range(1,4) for s in SCENES for n in (1,8)
                for e in (('P','B') if i%2 else ('B','P')))
    paired = sys.argv[2]=='repeat'
    if paired:
        binaries=['bin/M','bin/equal','bin/Btime']
        plan=repeat()
        (ROOT/'paired').touch()
    hashes={p:hashlib.sha256(Path(p).read_bytes()).hexdigest() for p in binaries}
    saved=ROOT/'binaries.json'
    if saved.exists():
        assert json.loads(saved.read_text())==hashes
    else:
        saved.write_text(json.dumps(hashes,indent=2)+'\n')
    todo=[k for k in plan if not ROOT.joinpath(*map(str,k),'ok').exists()]
    # Широкая маска реже свободна, порядок движков внутри пары не меняем.
    if not paired:
        todo.sort(key=lambda k: -k[1])
    while todo:
        key,cores,b,load,window=ready(todo[:1] if paired else todo)
        record(key,cores,b,load,window)
        if ROOT.joinpath(*map(str,key),'ok').exists():
            todo.remove(key)
    (ROOT/'done').touch()


if __name__=='__main__':
    main()
