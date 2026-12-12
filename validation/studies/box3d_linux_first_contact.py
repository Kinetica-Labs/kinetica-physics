"""Первый удар тела о плоский пол: ленты до шага, живые пары и координаты холодного контакта."""
import argparse
import csv
import json
import math
import struct
import tarfile
from pathlib import Path


def read_states(path, frame, body):
    with path.open('rb') as stream:
        magic, bodies, frames = struct.unpack('<8sII', stream.read(16))
        stride = 4 + bodies * 52
        if magic != b'KPSTATE1' or path.stat().st_size != 16 + frames * stride:
            raise ValueError(f'{path}: invalid KPSTATE1')
        if not (0 <= body < bodies and 1 <= frame < frames-1):
            raise ValueError(f'{path}: body or frame out of range')
        result = {}
        for f in range(frame-1, frame+2):
            stream.seek(16 + f * stride)
            if struct.unpack('<I', stream.read(4))[0] != f:
                raise ValueError(f'{path}: unexpected frame marker')
            stream.seek(52 * body, 1)
            row = struct.unpack('<13f', stream.read(52))
            if not all(map(math.isfinite, row)) or abs(math.hypot(*row[3:7]) - 1) > 1e-5:
                raise ValueError(f'{path}: invalid pose or velocity')
            result[f] = dict(position_m=row[:3], rotation_wxyz=row[3:7],
                             origin_velocity_m_s=row[7:10], angular_velocity_rad_s=row[10:13])
    return result


def compared(a, b):
    q, r = [tuple(x/math.hypot(*values) for x in values)
            for values in (a['rotation_wxyz'], b['rotation_wxyz'])]
    chord = min(math.dist(q, r), math.dist(q, tuple(-x for x in r)))
    return dict(position_mm=1000*math.dist(a['position_m'], b['position_m']),
                orientation_deg=math.degrees(4*math.asin(min(1.0, chord/2))),
                origin_velocity_m_s=math.dist(a['origin_velocity_m_s'], b['origin_velocity_m_s']),
                angular_velocity_rad_s=math.dist(a['angular_velocity_rad_s'], b['angular_velocity_rad_s']))


def live_keys(lines, frame, body):
    active = {i: [] for i in range(frame-1, frame+2)}
    first, previous = None, -1
    for row in csv.DictReader(lines):
        f = int(row['frame'])
        if f > frame + 1:
            break
        if f < previous:
            raise ValueError('unordered live keys')
        previous = f
        key = [int(row[k]) for k in ('body_a','body_b','part_a','part_b')]
        if body not in key[:2]:
            continue
        if first is None:
            first = f
        if f in active:
            if any(p['key'] == key for p in active[f]) or int(row['rows']) <= 0:
                raise ValueError(f'invalid positive key: {f} {key}')
            active[f].append(dict(key=key, rows=int(row['rows']), min_gap_mm=1000*float(row['min_gap_m']),
                                  normal=[float(row[n]) for n in ('nx','ny','nz')],
                                  feature=int(row['deepest_feature']), recycled_patch=int(row['recycled_patch']),
                                  persisted_point=int(row['persisted_point'])))
    return dict(first_positive_frame=first, contacts_by_step=active)


def read_keys(archive, scene, frame, body):
    names = {f'keys-{scene}-box-{engine}.keys': engine for engine in ('ours','box')}
    data = {}
    with tarfile.open(archive, 'r|gz') as tar:
        for member in tar:
            if member.name in names:
                # tarfile's streaming reader does not implement seekable() needed by TextIOWrapper.
                stream = tar.extractfile(member)
                data[names[member.name]] = live_keys((line.decode('ascii') for line in stream), frame, body)
            if len(data) == len(names):
                return data
    raise ValueError(f'{archive}: missing native-input replay keys')


def first_witness(path, frame, key):
    with path.open() as src:
        for line in src:
            record = json.loads(line)
            if record['frame'] != frame:
                continue
            for sample in record.get('samples', (record,)):
                if sample['key'] == key:
                    return sample
    raise ValueError(f'{path}: missing contact witness {frame} {key}')


def footprints(sample):
    points = {}
    for engine in ('original','matched','native'):
        witness = sample[engine]
        normal = witness['world_normal']
        if math.hypot(normal[0], normal[2]) > 1e-6 or abs(abs(normal[1])-1) > 1e-6:
            raise ValueError('XZ projection requires a vertical floor normal')
        point = 'world_mid_m' if engine == 'native' else 'world_a_m'
        pts = witness['points']
        if not pts:
            raise ValueError(f'{engine}: empty footprint')
        points[engine] = dict(xz_m=[(p[point][0], p[point][2]) for p in pts],
                              gap_mm=[1000*p['gap_m'] for p in pts])
    for engine in ('original','matched'):
        a, b = points[engine]['xz_m'], points['native']['xz_m']
        distances = [[math.dist(x, y) for y in b] for x in a]
        points[engine]['hausdorff_xz_to_native_mm'] = 1000*max(max(map(min,distances)),
                                                               max(map(min,zip(*distances))))
    return points


def analyze(args):
    states = {e: read_states(args.input / f'{args.scene}-{e}.kpstate', args.frame, args.body)
              for e in ('ours','box')}
    if args.matched:
        states['matched'] = read_states(args.matched, args.frame, args.body)
    delta = {e: {f: compared(state, states['box'][f]) for f, state in tape.items()}
             for e, tape in states.items() if e != 'box'}
    key = [0, args.body, 0, args.part]
    witness = first_witness(args.witness, args.frame, key)
    return dict(scene=args.scene, body=args.body, solver_step=args.frame, floor_key=key,
                common_state_driver='box', natural_pre_step=states, delta_to_native_pre_step=delta,
                common_state_live=read_keys(args.keys, args.scene, args.frame, args.body),
                common_state_cold_footprints=footprints(witness))


if __name__ == '__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('scene')
    cli.add_argument('input', type=Path, help='directory containing natural KPSTATE1 tapes')
    cli.add_argument('keys', type=Path, help='archive with the two live-key files on Box3D input')
    cli.add_argument('witness', type=Path, help='three-geometry witness JSONL on the Box3D input')
    cli.add_argument('--body', type=int, default=2)
    cli.add_argument('--frame', type=int, default=18)
    cli.add_argument('--part', type=int, default=0)
    cli.add_argument('--matched', type=Path, help='natural Kinetica tape with Box3D realized hull vertices')
    print(json.dumps(analyze(cli.parse_args()), indent=2, allow_nan=False))
