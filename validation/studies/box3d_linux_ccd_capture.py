"""Естественный первый удар, 2 кучи × 3 программы. Короткий контроль доли CCD вне замера скорости."""
import argparse
import csv
import hashlib
import json
import math
import os
import struct
import subprocess
from datetime import datetime, timezone
from pathlib import Path

from box3d_linux_run import COMMANDS, SCENES, quiet, sha


def save(path, obj):
    tmp = path.with_suffix(path.suffix+'.tmp')
    tmp.write_text(json.dumps(obj, indent=2, allow_nan=False)+'\n')
    tmp.replace(path)


def normalized(q):
    length = math.hypot(*q)
    if abs(length-1) > 1e-5:
        raise ValueError('invalid simulation rotation')
    return tuple(x/length for x in q)


def angle_rad(a, b):
    q, r = normalized(a), normalized(b)
    chord = min(math.dist(q,r), math.dist(q,tuple(-x for x in r)))
    return 4*math.asin(min(1, chord/2))


def decode(row):
    return dict(center=[float(row[f'com_{i}_m']) for i in 'xyz'],
                rotation=[float(row['q'+i]) for i in 'wxyz'],
                velocity=[float(row[f'v{i}_m_s']) for i in 'xyz'],
                omega=[float(row[f'w{i}_rad_s']) for i in 'xyz'])


def audit(path, body, frame):
    with path.open(newline='') as stream:
        rows = list(csv.DictReader(stream))
    if not rows or len({tuple(r[k] for k in ('frame','body','engine_body','dt_s','mass_kg','sampled','fraction')) for r in rows}) != 1:
        raise ValueError(f'{path}: missing or inconsistent CCD report')
    first = rows[0]
    if (int(first['frame']), int(first['body'])) != (frame, body):
        raise ValueError(f'{path}: unexpected frame or body')
    observed = int(first['sampled'])
    expected = ['before','uncut','after'] if observed else ['before','after']
    if [r['phase'] for r in rows] != expected or observed not in (0,1):
        raise ValueError(f'{path}: bad phase sequence')
    states = {r['phase']: decode(r) for r in rows}
    dt = float(first['dt_s'])
    result = dict(solver_observed=bool(observed), dt_s=dt, mass_kg=float(first['mass_kg']))
    if observed:
        f = float(first['fraction'])
        result.update(fraction=f, **ccd_closure(states, f, dt))
    return result


def ccd_closure(states, f, dt):
    start, end, applied = [states[k] for k in ('before','uncut','after')]
    if not 0 <= f <= 1 or not 0 < dt <= 1:
        raise ValueError('invalid CCD fraction or timestep')
    dx = [v-u for u,v in zip(start['center'],end['center'])]
    predicted = [u+f*d for u,d in zip(start['center'], dx)]
    v = end['velocity'].copy()
    v[1] += (1-f)*9.81*dt
    q0, q1 = normalized(start['rotation']), normalized(end['rotation'])
    sign = 1 if sum(a*b for a,b in zip(q0,q1)) >= 0 else -1
    blend = [(1-f)*a+f*sign*b for a,b in zip(q0,q1)]
    q = [a/math.hypot(*blend) for a in blend]
    err = dict(center_m=math.dist(predicted,applied['center']), rotation_rad=angle_rad(q,applied['rotation']),
               velocity_m_s=math.dist(v,applied['velocity']), omega_rad_s=math.dist(end['omega'],applied['omega']))
    limits = dict(center_m=2e-6, rotation_rad=2e-6, velocity_m_s=3e-6, omega_rad_s=5e-6)
    return dict(uncut_center_step_m=dx, uncut_rotation_rad=angle_rad(q0,q1),
                uncut_velocity_m_s=end['velocity'], uncut_omega_rad_s=end['omega'],
                applied_velocity_m_s=applied['velocity'], applied_omega_rad_s=applied['omega'],
                residual=err, limits=limits, closure_pass=all(err[k] <= v for k,v in limits.items()))


def tape(path):
    data = path.read_bytes()
    magic, n, frames = struct.unpack_from('<8sII', data)
    stride = 4 + 52*n
    if magic != b'KPSTATE1' or n == 0 or len(data) != 16+frames*stride:
        raise ValueError(f'{path}: bad KPSTATE1')
    return n, frames, stride, data[16:]


def traces(log, frames):
    trace = []
    for line in log.read_bytes().splitlines():
        if line.startswith(b'{"frame":'):
            if int(json.loads(line)['frame']) != len(trace):
                raise ValueError(f'{log}: unexpected TRACE ordinal')
            trace.append(line)
        if len(trace) == frames:
            return trace
    raise ValueError(f'{log}: missing TRACE frames')


def pose_rows(path, count, frames):
    lines = path.read_text().splitlines()
    if len(lines) != frames:
        raise ValueError(f'{path}: missing recorded poses')
    for line in lines:
        row = tuple(map(float,line.split()))
        if len(row) != count*7 or not all(map(math.isfinite,row)):
            raise ValueError(f'{path}: invalid pose frame')
        yield row


def identity(p, reference, reference_log, frames, body):
    n, fc, stride, short = tape(p['state'])
    if fc != frames:
        raise ValueError('wrong capture duration')
    last_pose = None
    matches = 0
    poses = pose_rows(p['poses'],n,frames)
    if reference:
        rn, rf, _, long = tape(reference)
        if rn != n or rf <= frames or short != long[:frames*stride]:
            raise ValueError(f"{p['state']}: state or velocity changed before selected step")
    for frame, row in enumerate(poses):
        last_pose = row[7*body:7*body+7]
        if reference:
            for i in range(n):
                offset = (frame+1)*stride + 4 + 52*i
                if struct.pack('<7f',*row[7*i:7*i+7]) != long[offset:offset+28]:
                    raise ValueError(f"{p['poses']}: pose changed at step {frame}, body {i}")
                matches += 1
    actual = traces(p['log'], frames)
    if reference_log and actual != traces(reference_log,frames):
        raise ValueError(f"{p['log']}: natural TRACE changed")
    check = dict(pre_step_states_exact=n*frames if reference else None,
                 post_step_poses_exact=matches if reference else None,
                 trace_lines_exact=frames if reference_log else None,
                 trace_sha256=hashlib.sha256(b'\n'.join(actual)+b'\n').hexdigest())
    return check, last_pose


def paths(folder, stem):
    return {k: folder/(stem+s) for k,s in dict(csv='.csv',log='.log',poses='.poses',state='.kpstate',
                                                clock='.clock',receipt='.json').items()}


def launch(args, scene, name, files, reference, baseline):
    exe = args.binaries/name
    engine = 'box' if name == 'box' else 'ours'
    scene_file = args.scenes/(scene+'.txt')
    cmd = ['taskset','-c','1',str(exe),*COMMANDS[engine]]
    frames = args.step+1
    env = dict(EDITOR_SCENE=str(scene_file),FRAMES=str(frames),KP_THREADS='1',TRACE='1',GRAVITY='9.81',
               KP_CCD_BODY=str(args.body),KP_CCD_FRAME=str(args.step),KP_CCD_OUTPUT=str(files['csv']),
               KP_ATOM_CLOCK=str(files['clock']),KP_ATOM_CAPTURE=str(files['state']),POSES_OUT=str(files['poses']))
    if engine == 'box':
        env['B3_SPLIT']='1'
    experiment = dict(command=cmd,env=env,exe_sha256=sha(exe),scene_sha256=sha(scene_file),
                      reference_sha256=sha(reference) if reference else None,
                      baseline_sha256=sha(baseline) if baseline else None)
    if files['receipt'].is_file():
        old = json.loads(files['receipt'].read_text())
        if old['identity'] != experiment:
            raise ValueError(f"{files['receipt']}: another experiment already exists here")
        if all(files[k].is_file() and sha(files[k]) == v for k,v in old['outputs'].items()):
            return
    inherited = {k:v for k,v in os.environ.items() if not k.startswith(('KP_','B3_'))}
    for key in ('SHIFT_M','TURN','SCENE','REVERSE','RENUMBER','VARIANT','FRAME_TIMES_OUT'):
        inherited.pop(key,None)
    load = quiet()
    started = datetime.now(timezone.utc).isoformat()
    with files['log'].open('wb') as log:
        subprocess.run(cmd,env={**inherited,**env},stdout=log,stderr=subprocess.STDOUT,check=True)
    outputs = {k:sha(p) for k,p in files.items() if k != 'receipt'}
    save(files['receipt'],dict(identity=experiment,load_pct=load,start_utc=started,outputs=outputs))
    print(scene,name,load,flush=True)


def contrasts(data, poses):
    b = data['box']
    result = {}
    for k in ('ours','ours-matched'):
        item = dict(final_origin_distance_mm=1000*math.dist(poses[k][:3],poses['box'][:3]),
                    final_orientation_deg=math.degrees(angle_rad(poses[k][3:],poses['box'][3:])))
        if data[k]['solver_observed'] and b['solver_observed']:
            for name in ('uncut_center_step_m','uncut_velocity_m_s','uncut_omega_rad_s',
                         'applied_velocity_m_s','applied_omega_rad_s'):
                item[name+'_difference_norm']=math.dist(data[k][name],b[name])
            item['uncut_rotation_difference_rad']=abs(data[k]['uncut_rotation_rad']-b['uncut_rotation_rad'])
        result[k]=item
    return result


def study(args):
    args.out.mkdir(parents=True,exist_ok=True)
    if (args.out/'ccd.done').exists():
        (args.out/'ccd.done').unlink()
    result = {}
    for idx,scene in enumerate(SCENES):
        data, poses = {}, {}
        order = ('ours','box','ours-matched') if idx==0 else ('box','ours-matched','ours')
        for name in order:
            files = paths(args.out,'ccd-'+scene+'-'+name)
            standard = name != 'ours-matched'
            ref = (args.inputs/f'{scene}-{name}.kpstate') if standard else None
            log = (args.baseline/f'baseline-1-{scene}-{name}.log') if standard else None
            launch(args,scene,name,files,ref,log)
            checks, poses[name] = identity(files,ref,log,args.step+1,args.body)
            data[name] = dict(identity=checks,**audit(files['csv'],args.body,args.step))
        result[scene] = dict(programs=data,against_box=contrasts(data,poses))
    summary = args.out/'ccd-summary.json'
    save(summary,result)
    save(args.out/'ccd.done',dict(sha256=sha(summary),runs=6,frames=args.step+1,body=args.body))


if __name__ == '__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    for arg in ('binaries','baseline','inputs','out'):
        cli.add_argument(arg,type=lambda s: Path(s).resolve())
    cli.add_argument('--scenes',type=Path,default=Path.home()/'CODE/kp-scenes')
    cli.add_argument('--body',type=int,default=2)
    cli.add_argument('--step',type=int,default=18)
    args = cli.parse_args()
    if args.body < 0 or args.step < 0:
        cli.error('body and step must be nonnegative')
    study(args)
