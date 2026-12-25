"""Сопоставляет ключи холодной геометрии и динамического шага на одном входном KPSTATE1."""
import argparse
import csv
import gzip
import hashlib
import json
import struct
from collections import Counter
from contextlib import ExitStack
from pathlib import Path


def file_sha(path):
    h = hashlib.sha256()
    with path.open('rb') as f:
        for block in iter(lambda: f.read(1 << 20), b''):
            h.update(block)
    return h.hexdigest()


def readable(path):
    if not path.exists() and Path(str(path)+'.gz').exists():
        path = Path(str(path)+'.gz')
    return gzip.open(path, 'rt', newline='') if path.suffix == '.gz' else path.open(newline='')


def grouped(rows, frames):
    row = next(rows, None)
    for frame in range(frames):
        data = {}
        while row is not None and int(row['frame']) == frame:
            key = tuple(int(row[v]) for v in ('body_a', 'body_b', 'part_a', 'part_b'))
            if min(key) < 0 or key[0] >= key[1] or key in data:
                raise ValueError(f'bad or repeated key at {frame}, {key}')
            data[key] = row
            row = next(rows, None)
        yield data
    if row is not None:
        raise ValueError('key records outside ordered frame range')


def group_file(stack, path, frames):
    return grouped(csv.DictReader(stack.enter_context(readable(path))), frames)


def cold_rows(keys, reasons, record, detail, summary):
    mask_counts, totals, refused = Counter(), Counter(), Counter()
    cold = {}
    for key, row in keys.items():
        k, m, b, kr, mr = (int(row[i]) for i in ('original_points','matched_points','native_points','original_rows','matched_rows'))
        mask = int(k>0) + 2*int(m>0) + 4*int(b>0)
        if not mask or min(k,m,b,kr,mr)<0 or kr>min(4,k) or mr>min(4,m) or b>4 or (not b)!=(key in reasons):
            raise ValueError(f'bad raw/reduced point counts or unaccounted rejection on {key}')
        cold[key] = (kr, mr, b)
        mask_counts[mask] += 1
        for name, value in zip(('original','matched','reference','original_points','matched_points','native_points','original_rows','matched_rows'),
                               (k>0,m>0,b>0,k,m,b,kr,mr)):
            totals[name] += value
        if not b:
            reject = reasons[key]
            reason = reject['native_reason']
            refused[f'mask{mask}:{reason}'] += 1
            if reason in ('face_gap','edge_gap'):
                gap_mm = 1000*float(reject['sat_gap_m'])
                band = 'g<=20' if gap_mm<=20 else '20<g<=20.1' if gap_mm<=20.1 else 'g>20.1'
                summary.sat_gaps[f'mask{mask}:{reason}:{band}'] += 1
                if k and kr:
                    summary.solved_sat_gaps[f'mask{mask}:{reason}:{band}'] += 1
                tag = f'negative_mask{mask}:{reason}:{band}'
                summary.sample(tag,key,record)
            if k and not b:
                summary.opposite['K_only_raw']+=1
                summary.opposite['K_only_rows_positive']+=bool(kr)
                summary.opposite['K_and_matched_only_raw']+=bool(m)
        elif not k:
            summary.opposite['B_only_raw']+=1
            summary.opposite['B_and_matched_only_raw']+=bool(m)
        if bool(k) != bool(b) or (k and m and b and kr!=b):
            label = 'cold_K_only' if not b else 'cold_B_only' if not k else 'both_different_rows'
            summary.sample(label,key,record)
    if set(reasons)-set(keys) or [mask_counts[i] for i in range(8)]!=detail['mask_counts']:
        raise ValueError('per-key catalog disagrees with independent three-set merge')
    if any(totals[name]!=int(record[name]) for name in record if name!='frame'):
        raise ValueError('per-key sums disagree with frame counters')
    summary.masks.update(mask_counts)
    summary.cold.update(totals)
    summary.reasons.update(refused)
    return cold


class Summary:
    def __init__(self):
        self.cold, self.masks, self.reasons = Counter(), Counter(), Counter()
        self.sat_gaps, self.solved_sat_gaps, self.opposite = Counter(), Counter(), Counter()
        self.balance = {'patches': Counter(), 'rows': Counter()}
        self.history, self.first = Counter(), {}

    def sample(self, label, key, record, live=None):
        if label not in self.first:
            self.first[label] = dict(frame=int(record['frame']), key=list(key))
            if live is not None:
                self.first[label]['live'] = live

    def compare_live(self, cold, k, b, record):
        for key in sorted(cold.keys() | k.keys() | b.keys()):
            kr, mr, br = cold.get(key, (0,0,0))
            kl = int(k[key]['rows']) if key in k else 0
            bl = int(b[key]['rows']) if key in b else 0
            if (key in k and not 0<kl<=4) or (key in b and not 0<bl<=4):
                raise ValueError(f'live table contains an invalid patch on {key}')
            if (kl>0)!=(kr>0):
                tag = 'K_live_only' if kl else 'K_cold_only'
                carry = k[key]['recycled_patch'] if kl else 'absent'
                self.history[f'{tag}:recycled={carry}'] += 1
                self.sample(tag, key, record, k.get(key))
            if (bl>0)!=(br>0):
                tag = 'B_live_only' if bl else 'B_cold_only'
                persist = b[key]['persisted_point'] if bl else 'absent'
                self.history[f'{tag}:persisted={persist}'] += 1
                self.sample(tag,key,record,b.get(key))
            for metric, v in (('rows', (kl,kr,mr,br,bl)), ('patches', (kl>0,kr>0,mr>0,br>0,bl>0))):
                a, x, y, z, e = v
                d = self.balance[metric]
                d['live_K']+=a; d['cold_K']+=x; d['cold_matched']+=y; d['cold_B']+=z; d['live_B']+=e
                d['K_live_minus_cold']+=a-x; d['K_hulls_minus_realized']+=x-y
                d['K_realized_minus_B_cold']+=y-z; d['B_cold_minus_live']+=z-e; d['live_gap']+=a-e


def header(state):
    with state.open('rb') as f:
        magic, bodies, frames = struct.unpack('<8sII', f.read(16))
    if magic!=b'KPSTATE1' or not bodies or frames!=600 or state.stat().st_size!=16+frames*(4+52*bodies):
        raise ValueError(f'invalid 600-frame state {state}')
    return bodies, frames


def counterexample(state, path, frame, bodies):
    with state.open('rb') as f:
        f.seek(16 + frame*(4+52*bodies))
        if f.read(4)!=struct.pack('<I',frame):
            raise ValueError('bad frame marker')
        data = f.read(bodies*52)
    path.write_bytes(struct.pack('<8sIII', b'KPSTATE1', bodies, 1, 0)+data)
    return dict(original_frame=frame, sha256=file_sha(path), file=path.name)


def report(args):
    bodies, frames = header(args.state)
    if bool(args.live_k)!=bool(args.live_b):
        raise ValueError('expected both live programs')
    named = lambda suffix: Path(str(args.stem)+suffix)
    summary = Summary()
    with ExitStack() as stack:
        records = csv.DictReader(stack.enter_context(readable(named('.csv'))))
        details = stack.enter_context(readable(named('.jsonl')))
        keys = group_file(stack,named('-keys.csv'),frames)
        rejected = group_file(stack,named('-refused.csv'),frames)
        live = [group_file(stack,p,frames) for p in (args.live_k,args.live_b)] if args.live_k else []
        for frame in range(frames):
            rec, detail = next(records), json.loads(next(details))
            if int(rec['frame'])!=frame or detail['frame']!=frame:
                raise ValueError(f'missing or repeated frame {frame}')
            cold = cold_rows(next(keys),next(rejected),rec,detail,summary)
            if live:
                summary.compare_live(cold,next(live[0]),next(live[1]),rec)
        if any(next(i,None) is not None for i in [records,details,keys,rejected,*live]):
            raise ValueError('trailing records')
    cols = ('K_live_minus_cold','K_hulls_minus_realized','K_realized_minus_B_cold','B_cold_minus_live')
    if live and any(sum(c[x] for x in cols)!=c['live_gap'] for c in summary.balance.values()):
        raise ValueError('signed contact/point decomposition does not close')
    frames_keys = sorted({(r['frame'],*r['key']) for r in summary.first.values()})
    plan = args.output.with_suffix('.keys.txt')
    plan.write_text(''.join(' '.join(map(str,row))+'\n' for row in frames_keys))
    first_diff = [v['frame'] for k,v in summary.first.items() if k in ('cold_K_only','cold_B_only')]
    immutable = {'scene':file_sha(args.scene),'state':file_sha(args.state)}
    inputs = [named(x) for x in ('.csv','.jsonl','-keys.csv','-refused.csv')]
    if live:
        inputs.extend([args.live_k,args.live_b])
    actual = [p if p.exists() else Path(str(p)+'.gz') for p in inputs]
    result = dict(bodies=bodies,frames=frames,sha256=immutable,inputs={p.name:file_sha(p) for p in actual},
                  cold_totals=summary.cold,raw_masks=summary.masks,negative_native_queries=summary.reasons,
                  native_sat_gaps_mm=summary.sat_gaps,original_positive_rows_sat_gaps_mm=summary.solved_sat_gaps,
                  opposite_presence=summary.opposite,
                  first=summary.first,planned_keys=plan.name)
    if live:
        result.update(signed_balance=summary.balance,live_cold_membership=summary.history)
    if first_diff:
        result['minimal_state'] = counterexample(args.state,args.output.with_suffix('.one.kpstate'),min(first_diff),bodies)
    args.output.write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')


if __name__=='__main__':
    ap=argparse.ArgumentParser(description=__doc__)
    for name in ('scene','state','stem','output'):
        ap.add_argument(name,type=Path)
    ap.add_argument('--live-k',type=Path)
    ap.add_argument('--live-b',type=Path)
    report(ap.parse_args())
