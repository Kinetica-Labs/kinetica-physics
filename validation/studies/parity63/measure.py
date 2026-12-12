"""Пары M/B на закреплённом ядре. Перезапуск сохраняет сырые данные, включая отклонённые."""
import csv
import fcntl
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

WINDOW = 'heap-64 heapb-64 heap-27 editor-scene heap-8 heapb-27 editor-bounded'.split()
STACKS = 'column100 stack-pyr140 stack-pyr285 stack-pyr385 stack-pyr385-j stack-towers200 stack-towers200-j column400 column400-j'.split()
CPU = 8
ROOT = Path('raw')
paused = False


def resume(*_):
    global paused
    paused = True


def sha(path):
    with open(path, 'rb') as f:
        h = hashlib.sha256()
        for part in iter(lambda: f.read(1024 * 1024), b''):
            h.update(part)
        return h.hexdigest()


def sample():
    counters = {}
    for line in Path('/proc/stat').read_text().splitlines():
        cpu, *fields = line.split()
        if cpu in (f'cpu{CPU}', f'cpu{CPU+12}'):
            data = list(map(int, fields[:8]))
            counters[cpu] = (sum(data), data[3] + data[4])
    assert len(counters) == 2
    return counters


def usage(before, after):
    out = []
    for cpu, (t0, i0) in before.items():
        t1, i1 = after[cpu]
        out.append(100 * (1 - (i1-i0)/(t1-t0)) if t1 > t0 else 100)
    return out


def idle(key, clock):
    global paused
    while True:
        paused = False
        start, a = time.time_ns(), sample()
        time.sleep(1)
        b = sample()
        load = os.getloadavg()[0]
        busy = usage(a, b)
        with (ROOT / 'probes.jsonl').open('a') as log:
            print(json.dumps([start, str(key), a, b, busy, load, paused]), file=log)
        if not paused and max(busy) < 25:
            return b, busy, load
        time.sleep(3)


def execute(cmd, env, path, lock, clock):
    before, busy, load = idle(path, clock)
    with (path / 'log').open('wb') as f, (path / 'err').open('wb') as g:
        start = time.time_ns()
        subprocess.run(['taskset', '-c', str(CPU)] + cmd, env=env, stdout=f, stderr=g,
                       pass_fds=(lock.fileno(),), timeout=1200, check=True)
        end = time.time_ns()
    during = usage(before, sample())
    after = os.getloadavg()[0]
    return dict(start=start, end=end, before=busy, load=load, during=during, after=after, background=max(load, after) >= 12,
                dirty=paused or (clock and (during[1] >= 25)), cpu=CPU)


def inputs(engine, scene, steps, path, clock):
    spec = 'kp-scenes-canon/' + scene + '.txt'
    frames = 600 if clock or scene in WINDOW else 1200
    exe = 'bin/' + engine
    cmd = [exe, 'realtime', str(steps), '--box3d']
    env = dict(PATH=os.defpath, LC_ALL='C', KP_THREADS='1', FRAMES=str(frames), TRACE='1', EDITOR_SCENE=spec)
    if engine == 'B':
        cmd = [exe] + (['32','240','480'] if steps == 32 else ['4','30','60'])
    else:
        env['KP_TOLERANCES'] = spec + '.tol'
    if clock:
        env['FRAME_TIMES_OUT'] = str(path / 'ms')
    else:
        env['COUNTS_OUT'] = str(path / 'counts.csv')
        if scene in WINDOW:
            env['POSES_OUT'] = str(path / 'poses')
    files = [exe, spec, spec + '.tol']
    if 'POSES_OUT' in env:
        files.append('bin/depth')
    return dict(cmd=cmd, env=env, hashes={p:sha(p) for p in files})


def inspect(path, env, lock):
    trace = [json.loads(s) for s in (path / 'log').read_text().splitlines() if s.startswith('{"frame":')]
    n = int(env['FRAMES'])
    assert [r['frame'] for r in trace] == list(range(n))
    json.dumps(trace, allow_nan=False)
    if 'FRAME_TIMES_OUT' in env:
        rows = list(csv.reader((path / 'ms').open()))
        assert [int(r[0]) for r in rows] == list(range(n))
        times = sorted(float(r[1]) for r in rows)
        assert times[0] > 0 and all(map(math.isfinite, times))
        return dict(ms=[times[n//2], times[99*n//100], times[-1]])
    counts = list(csv.DictReader((path / 'counts.csv').open()))
    assert [int(r['frame']) for r in counts] == list(range(n))
    result = dict(last=trace[-1], f599=trace[599], counts=counts[-1],
                  fastest=max(r['fastest_m_s'] for r in trace), away=max(r['away_mm'] for r in trace))
    if 'POSES_OUT' in env:
        spec = env['EDITOR_SCENE']
        cmd = ['taskset','-c',str(CPU),'bin/depth',spec,spec+'.tol',env['POSES_OUT']]
        with (path / 'depth.csv').open('w') as out:
            subprocess.run(cmd, stdout=out, timeout=1200, check=True, pass_fds=(lock.fileno(),))
        rows = list(csv.DictReader((path / 'depth.csv').open()))
        depths = [float(r['depth_mm']) for r in rows]
        assert len(depths) == n and all(map(math.isfinite, depths))
        for row in rows:
            if row['direct_record_mm']:
                assert abs(float(row['direct_record_mm']) - float(row['depth_mm'])) < 1e-4
        result.update(peak=max(depths), mean=sum(depths)/n, peak_frame=depths.index(max(depths)))
    return result


def measure(engine, scene, steps, path, clock, lock):
    params = inputs(engine, scene, steps, path, clock)
    done = path / 'done.json'
    if done.exists():
        record = json.loads(done.read_text())
        assert record['inputs'] == params
        for p, digest in record['files'].items():
            assert sha(path / p) == digest
        return
    while True:
        if path.exists():
            path.rename(path.with_name(path.name + '.partial-' + str(time.time_ns())))
        path.mkdir(parents=True)
        info = execute(params['cmd'], params['env'], path, lock, clock)
        (path / 'run.json').write_text(json.dumps(info))
        if info['dirty']:
            continue
        info.update(inspect(path, params['env'], lock))
        assert params == inputs(engine, scene, steps, path, clock)
        info.update(inputs=params, files={p.name:sha(p) for p in path.iterdir()})
        tmp = path / 'result.tmp'
        tmp.write_text(json.dumps(info, allow_nan=False) + '\n')
        tmp.replace(done)
        print(path, info.get('ms', info.get('peak', info.get('last'))), flush=True)
        return


def main(mode, candidate, steps, *scenes):
    steps = int(steps)
    assert mode in ('time', 'quality') and steps in (4,32)
    clock = mode == 'time'
    with (ROOT / 'cpu8.lock').open('a') as lock:
        for scene in scenes or WINDOW + STACKS:
            assert scene in WINDOW + STACKS
            for r in range(5 if clock else 1):
                fcntl.flock(lock, fcntl.LOCK_EX)
                order = [candidate, 'B']
                if clock and candidate=='P9':
                    order.insert(0,'T2')
                elif clock and (candidate in ('P6','T1') or (scene == 'heap-64' and candidate == 'P1')):
                    order.insert(0, 'P0')
                for engine in (order if r % 2 == 0 else reversed(order)):
                    base = ROOT / mode / (candidate if clock else engine) / str(steps) / scene
                    path = base / str(r+1) / engine if clock else base
                    measure(engine, scene, steps, path, clock, lock)
                fcntl.flock(lock, fcntl.LOCK_UN)


if __name__ == '__main__':
    signal.signal(signal.SIGCONT, resume)
    main(*sys.argv[1:])
