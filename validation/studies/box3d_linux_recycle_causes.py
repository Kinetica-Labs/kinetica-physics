"""Границы выводов о причинах свежего поиска из прежних ключей, маршрутов и KPSTATE1."""
import argparse
from collections import Counter, defaultdict
import csv
import json
import struct
import tarfile
from pathlib import Path

from box3d_linux_ccd_capture import tape

KEY = ('body_a','body_b','part_a','part_b')


def routes(path):
    out=defaultdict(dict)
    with path.open(newline='') as file:
        for row in csv.DictReader(file):
            frame=int(row['frame'])
            key=tuple(int(row[x]) for x in KEY)
            if key in out[frame]:
                raise ValueError(f'{path}: duplicate key')
            out[frame][key]=row['operation']
    return out


def live(stream):
    header=next(stream).decode().strip().split(',')
    if header[:6]!=['frame',*KEY,'rows'] or header[-2]!='recycled_patch':
        raise ValueError('unexpected positive-key columns')
    group={}
    frame=0
    for text in stream:
        col=text.split(b',')
        at=int(col[0])
        if at<frame or at>=600:
            raise ValueError('unordered live keys')
        while frame<at:
            yield group
            group={}
            frame+=1
        key=tuple(map(int,col[1:5]))
        if key in group or not 0<int(col[5])<=4:
            raise ValueError('invalid solved key')
        group[key]=bool(int(col[-2]))
    while frame<600:
        yield group
        group={}
        frame+=1


def angle_gate(body_poses, ref_frame, frame, key):
    # Левая смена мира и постоянная правая смена главных осей сохраняют dot двух ориентаций.
    # Порог находится в квадрате dot. Оставляем запас от преобразования в binary32.
    cos2=min(sum(x*y for x,y in zip(body_poses[ref_frame][b],body_poses[frame][b]))**2 for b in key[:2])
    diff=cos2-0.99240388
    return 'rotation' if diff< -2e-6 else ('translation_or_arc' if diff>2e-6 else 'angle_boundary')


def poses(path):
    n,frames,stride,data=tape(path)
    if frames!=600:
        raise ValueError('expected complete source tape')
    return [[struct.unpack_from('<4f',data,f*stride+4+i*52+12) for i in range(n)] for f in range(frames)]


def frames_for(args, groups, kr, br):
    all_counts,selected,negative,box_cases=Counter(),Counter(),Counter(),Counter()
    previous_visits, previous_slots=Counter(),Counter()
    examples={}
    prev, ever={},set()
    q=poses(args.tape)
    for f,keys in enumerate(groups):
        kroute=kr.get(f,{})
        reusable_bodies={b for key, reused in keys.items() if reused for b in key[:2]}
        reusable_bodies.update(b for key,r in kroute.items() if r.startswith('recycle_') for b in key[:2])
        if reusable_bodies:
            reusable_bodies.add(0)  # The unique static floor's fast bit is cleared each frame.
        current={}
        for key,reused in keys.items():
            if reused:
                if key not in prev:
                    raise ValueError('recycled positive key has no previous solver slot')
                current[key]=prev[key]
                continue
            current[key]=f
            reason=proven_reason(key,prev,ever,reusable_bodies,q,f)
            all_counts[reason]+=1
            if f in kr:
                if kroute.get(key)!='fresh_positive':
                    raise ValueError(f'positive live key conflicts with route: {f} {key}')
                selected[reason]+=1
                rb=br[f].get(key,'not_visited')
                box_cases[reason+'/'+rb]+=1
                examples.setdefault(reason+'/'+rb,dict(frame=f,key=key,previous_reference=prev.get(key)))
        if f in kr:
            for key,route in kroute.items():
                if route.startswith('fresh_'):
                    if f-1 in kr:
                        prior=kr[f-1].get(key,'new_broadphase_candidate')
                        previous_visits[route+'/'+prior]+=1
                        if key in keys:
                            slot=proven_reason(key,prev,ever,reusable_bodies,q,f)
                            previous_slots[prior+'/'+slot]+=1
                    if key in keys:
                        continue
                    reason=negative_reason(key,f,prev,kr,reusable_bodies)
                    negative[route+'/'+reason]+=1
                    examples.setdefault(route+'/'+reason,dict(frame=f,key=key,previous_reference=prev.get(key)))
        ever.update(keys)
        prev=current
    return dict(all_600_prepared_fresh=all_counts, selected_frames=sorted(kr),
                selected_prepared_fresh=selected, selected_prior_and_native=box_cases,
                consecutive_pairs=sum(f-1 in kr for f in kr), previous_candidate_route=previous_visits,
                previous_candidate_of_prepared_fresh=previous_slots,
                selected_fresh_without_solver_row=negative, examples=examples)


def proven_reason(key, prev, seen, bodies, q, frame):
    if key not in prev:
        return 'returning_without_positive_slot' if key in seen else 'first_positive_slot'
    if not all(i in bodies for i in key[:2]):
        return 'previous_positive_fast_or_pose'
    return 'previous_positive_proven_pose_'+angle_gate(q,prev[key],frame,key)


def negative_reason(key, frame, prev, kr, bodies):
    allowed=all(i in bodies for i in key[:2])
    if key in prev:
        return 'previous_positive_pose' if allowed else 'previous_positive_fast_or_pose'
    if frame==0:
        return 'first_frame'
    if frame-1 not in kr:
        return 'previous_candidates_unrecorded'
    old=kr[frame-1].get(key,'not_visited')
    if old=='not_visited':
        return 'new_broadphase_candidate'
    if old=='fresh_positive':
        return 'previous_fresh_manifold_without_solver_slot'
    if old not in ('sphere_reject','far_certificate','fresh_empty','recycle_empty'):
        return 'previous_'+old
    return 'previous_empty_pose' if allowed else 'previous_empty_fast_or_pose'


def main(args):
    k,b=(routes(args.routes/f'routes-{args.scene}-box-{p}.routes.csv') for p in ('ours','box'))
    if set(k)!=set(b):
        raise ValueError('route frames do not agree')
    name=f'keys-{args.scene}-box-ours.keys'
    with tarfile.open(args.archive,'r|gz') as tar:
        for entry in tar:
            if entry.name==name:
                result=frames_for(args,live(tar.extractfile(entry)),k,b)
                args.output.write_text(json.dumps(result,indent=2)+'\n')
                return
    raise ValueError(f'missing {name}')


if __name__=='__main__':
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('scene')
    for arg in ('routes','archive','tape','output'):
        cli.add_argument(arg,type=Path)
    main(cli.parse_args())
