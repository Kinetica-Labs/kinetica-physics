"""Сводка из распакованного архива. Прерывается при несовпадении входа, прибора или счётчика кадров."""
from hashlib import sha256
import json
import math
from pathlib import Path
import re
from statistics import mean, median, stdev

from rounds import SCENES, RUNS, STACK, LABELS, sha


def interval(xs):
    assert len(xs) == 5
    value = mean(xs)
    radius = 2.776 * stdev(xs) / math.sqrt(5)
    return [value, value - radius, value + radius]


def trace(lines, frames):
    data = [s for s in lines if s.startswith('{"frame":')]
    states = [json.loads(s) for s in data]
    assert [s['frame'] for s in states] == list(range(frames))
    return states, sha256(('\n'.join(data) + '\n').encode()).hexdigest()


def read(root, folder, key, engine, name, frames, hashes):
    base = root / 'raw' / folder
    log = base / (key + '.log')
    info = json.loads((base / (key + '.json')).read_text())
    assert sha(log) == info['log'] and sha(base / (key + '.err')) == info['err']
    params = info['params']
    scene, _, limit = name.partition('@')
    cmd = ['bin/' + engine] + (['32', '240', '480'] if engine == 'B' else ['realtime', '8'])
    if limit and engine != 'B':
        cmd += ['--direct-rows=' + limit]
    assert params['cmd'] == cmd and params['exe'] == hashes['bin/' + engine]
    assert params['scene'] == hashes['../kp-scenes/' + scene + '.txt']
    env = params['env']
    assert Path(env['EDITOR_SCENE']).name == scene + '.txt'
    assert env['KP_THREADS'] == '1' and env['FRAMES'] == str(frames) and env['TRACE'] == '1'
    assert ('KP_OVERLAP' in env) == (folder == 'window')
    assert ('KP_FRAME_STAGES' in env) == (folder == 'stages')
    assert info['status'] == 0 and info['end'] > info['start']
    if info['mask'] == [9]:
        assert max(info['before']) <= 25
    else:
        assert folder in ('quality', 'window') and info['mask'] == [10, 11, 22, 23] and info['before'] is None
    lines = log.read_text().splitlines()
    states, digest = trace(lines, frames)
    assert digest == info['trace']
    title = 'box3d 32 240/480 Гц' if engine == 'B' else 'kinetica realtime 8'
    assert sum(s.startswith(title) and f'кадров {frames}:' in s for s in lines) == 1
    line, = [s for s in lines if s.startswith('кадр, мс:')]
    ms = dict(re.findall(r'(медиана|95 %|99 %|наибольший|среднее)\s+([.\d]+)', line))
    assert {k: float(ms[k]) for k in LABELS} == info['ms']
    return info, states, lines


def triples(root, hashes):
    traces, rejected, recovered = {}, [], []
    raw = {s: [] for s in RUNS}
    first = {s: [] for s in RUNS}
    last = [0, 0]
    for r in range(1, 6):
        for j in range(len(RUNS)):
            i = (j + 3 * (r - 1)) % len(RUNS)
            s = RUNS[i]
            k = 0
            while True:
                triple, peak, load1 = {}, 0, 0
                for e in ('KNB' if (r + i) % 2 else 'BNK'):
                    key = f'r{r}-{s}-{e}-{k}'
                    row, _, _ = read(root, 'time', key, e, s, 600, hashes)
                    # Досъёмка пропущенных троек происходит после пяти полных кругов.
                    assert (last[0] if k < 5 else last[1] if triple else 0) < row['start']
                    last[int(k >= 5)] = row['end']
                    assert row['load_before'] < 12 and row['load_after'] >= 0
                    assert traces.setdefault((s, e), row['trace']) == row['trace'], key
                    triple[e] = row['ms']
                    peak = max(peak, row['during'][1])
                    load1 = max(load1, row['load_after'])
                if k == 0:
                    first[s].append(triple)
                if peak <= 25 and load1 < 12:
                    raw[s].append(triple)
                    if k >= 5:
                        recovered.append([s, r, k])
                    break
                rejected.append([s, r, k, peak, load1])
                k += 1
    assert len(list((root / 'raw/time').glob('*.json'))) == 3 * (5 * len(RUNS) + len(rejected))
    return raw, first, traces, rejected, recovered


def comparison(rows):
    out = {}
    for a, b in ('NK', 'NB', 'KB'):
        out[a + '/' + b] = {m: interval([row[a][m] / row[b][m] for row in rows]) for m in LABELS}
    return out


def aggregate(raw):
    output = {}
    for a, b in ('NK', 'NB', 'KB'):
        metrics = {}
        for m in LABELS:
            def ratio(scene, k):
                return raw[scene][k][a][m] / raw[scene][k][b][m]
            by_scene = [mean(ratio(s, k) for k in range(5)) for s in SCENES]
            by_round = [mean(ratio(s, k) for s in SCENES) for k in range(5)]
            metrics[m] = dict(arithmetic=mean(by_scene), geometric=math.exp(mean(math.log(x) for x in by_scene)),
                              paired=interval(by_round))
        output[a + '/' + b] = metrics
    return output


def timing(root, hashes):
    raw, first, traces, rejected, recovered = triples(root, hashes)
    by_scene = {}
    for s, rows in raw.items():
        by_scene[s] = dict(n=len(rows), original=comparison(first[s]), ratios=comparison(rows),
                           ms={e: [median(row[e][m] for row in rows) for m in LABELS] for e in 'KNB'},
                           traces={e: traces[s, e] for e in 'KNB'}, same=traces[s, 'N'] == traces[s, 'K'])
    return dict(scenes=by_scene, aggregate=aggregate(raw), original=aggregate(first), rejected=rejected, recovered=recovered)


def stacks(root, hashes):
    output = {}
    for s in STACK:
        rows = {e: read(root, 'quality', s + '-' + e, e, s, 1200, hashes)[1] for e in 'KNB'}
        def delta(i):
            return [rows['N'][i][m] - rows['K'][i][m] for m in ('away_mm', 'tilt_deg')]
        def ok(i):
            d, t = delta(i)
            return d <= 0.50000001 and t <= 0.02000001
        output[s] = dict(fall={e: next((r['frame'] for r in run if r['tilt_deg'] > 90), None) for e, run in rows.items()},
                         first_difference=next((i for i in range(1200) if rows['K'][i] != rows['N'][i]), None),
                         first_excess=next((i for i in range(1200) if not ok(i)), None),
                         speed={i: rows['N'][i]['fastest_m_s'] for i in (599, 1199)},
                         samples={i: dict(delta=delta(i), ok=ok(i),
                                          **{e: [run[i][m] for m in ('away_mm', 'tilt_deg')] for e, run in rows.items()})
                                  for i in (599, 1199)})
    return output


def replay(root, s, e, digest, hashes):
    base = root / 'raw/replay' / (s + '-' + e)
    stamps = {Path(p).name: h for h, p in (line.split() for line in base.with_suffix('.done').read_text().splitlines())}
    assert stamps[e] == hashes['bin/' + e] and stamps[s + '.txt'] == hashes['../kp-scenes/' + s + '.txt']
    log, mm = base.with_suffix('.log'), base.with_suffix('.mm')
    assert sha(log) == stamps[log.name] and sha(mm) == stamps[mm.name]
    assert trace(log.read_text().splitlines(), 600)[1] == digest
    rows = [line.split() for line in mm.read_text().splitlines()]
    assert [int(row[0]) for row in rows] == list(range(600))
    depths = [float(row[1]) for row in rows]
    frame = depths.index(max(depths))
    return dict(mm=[max(depths), mean(depths)], frame=frame, pair=list(map(int, rows[frame][2:])),
                poses=stamps[base.name + '.poses'])


def windows(root, hashes, scenes):
    output = {}
    for s in SCENES[-7:]:
        data = {e: replay(root, s, e, scenes[s]['traces'][e], hashes) for e in 'KNB'}
        for e in 'KN':
            meta, _, lines = read(root, 'window', s + '-' + e, e, s, 600, hashes)
            assert meta['trace'] == scenes[s]['traces'][e]
            line, = [l for l in lines if l.startswith('перекрытие:')]
            printed = list(map(float, re.findall(r'([\d.]+) мм', line)))
            assert len(printed) == 2
            data[e]['printed'] = printed
            data[e]['confirmed'] = all(abs(x - y) <= t for x, y, t in zip(data[e]['mm'], printed, (0.0051, 0.00051)))
        output[s] = dict(**data, delta=[b - a for a, b in zip(data['K']['mm'], data['N']['mm'])])
    return output


def diagnostics(root, scenes):
    states = root / 'raw/states'
    count = root / 'raw/coverage'
    output = {}
    for s in RUNS:
        rows = [tuple(map(int, l.split())) for l in (count / (s + '.rows')).read_text().splitlines()]
        fast = [(a, b) for a, b in rows if 2 * b >= a]
        assert trace((count / (s + '.log')).read_text().splitlines(), 600)[1] == scenes[s]['traces']['N']
        hashes = {}
        for key in ('N1', 'N4', 'N12', 'K1'):
            p = states / (s + '-' + key)
            hashes[key] = p.with_suffix('.hash').read_text().splitlines()
            assert len(hashes[key]) == 600
            assert trace(p.with_suffix('.log').read_text().splitlines(), 600)[1] == scenes[s]['traces'][key[0]]
        diff = [i for i in range(600) if hashes['K1'][i] != hashes['N1'][i]]
        output[s] = dict(groups=len(rows), accepted=len(fast), pairs=sum(a for a, b in fast), wide=sum(b for a, b in fast),
                         first=diff[0] if diff else None, different=len(diff),
                         threads=sum(len({hashes[e][i] for e in ('N1', 'N4', 'N12')}) > 1 for i in range(600)))
    return output


def jitter(root):
    data = {}
    for seed in (17, 37, 101, 509):
        stem = root / 'raw/jitter' / str(seed)
        rows = {e: trace(Path(f'{stem}-{e}.log').read_text().splitlines(), 600)[0] for e in 'KN'}
        data[seed] = {m: rows['N'][599][m] - rows['K'][599][m] for m in ('away_mm', 'tilt_deg')}
    return data


def stages(root, hashes):
    output = {}
    for j, s in enumerate(SCENES[1:4]):
        values = []
        for r in range(1, 6):
            attempt = 0
            while True:
                pair, load, load1 = {}, 0, 0
                for e in ('KN' if (r + j) % 2 else 'NK'):
                    key = f'r{r}-{s}-{e}-{attempt}'
                    info, _, _ = read(root, 'stages', key, e, s, 180, hashes)
                    assert info['load_before'] < 12 and info['load_after'] >= 0
                    load = max(load, info['during'][1])
                    load1 = max(load1, info['load_after'])
                    csv = root / 'raw/stages' / (key + '.csv')
                    assert sha(csv) == info['csv']
                    rows = [list(map(float, l.split())) for l in csv.read_text().splitlines()]
                    assert len(rows) == 180 and all(len(row) == 14 for row in rows)
                    warm, normal, rub = [mean(row[i] for row in rows) for i in (6, 8, 10)]
                    pair[e] = [warm, normal, rub, warm + normal + rub]
                if load <= 25 and load1 < 12:
                    values.append(pair)
                    break
                attempt += 1
        output[s] = dict(means={e: [mean(p[e][i] for p in values) for i in range(4)] for e in 'KN'},
                         ratios=[interval([p['N'][i] / p['K'][i] for p in values]) for i in range(4)])
    return output


def detailed_poses(root, name, engine, hashes):
    key = root / 'raw/precise' / f'{name}-{engine}'
    stamps = {Path(p).name: h for h, p in (line.split() for line in key.with_suffix('.done').read_text().splitlines())}
    assert stamps[engine] == hashes['bin/' + engine] and stamps[name + '.txt'] == hashes['../kp-scenes/' + name + '.txt']
    log, frames = key.with_suffix('.log'), key.with_suffix('.frames')
    assert sha(log) == stamps[log.name] and sha(frames) == stamps[frames.name]
    trace_id = trace(log.read_text().splitlines(), 1200)[1]
    assert trace_id == json.loads((root / 'raw/quality' / (key.name + '.json')).read_text())['trace']
    data = [list(map(float, line.split())) for line in frames.read_text().splitlines()]
    assert len(data) == 3 and all(math.isfinite(x) for values in data for x in values)
    return {i: [values[j:j+7] for j in range(0, len(values), 7)] for i, values in zip((0, 599, 1199), data)}


def tilt(pose):
    # Полуугол между Y и R Y. atan2 сохраняет разрешение вблизи нуля.
    _, _, _, w, x, y, z = pose
    return math.degrees(2 * math.atan2(math.hypot(x, z), math.hypot(w, y)))


def rotation_difference(a, b):
    # q и −q задают одну ориентацию. Для меньшей хорды c на единичной сфере угол равен 4 asin(c/2).
    def normalized(q):
        length = math.hypot(*q)
        return [t / length for t in q]
    x, y = normalized(a[3:]), normalized(b[3:])
    chord = min(math.dist(x, y), math.dist(x, [-t for t in y]))
    return math.degrees(4 * math.asin(chord / 2))


def check_positions(initial, a, b):
    assert len(initial) == len(a) == len(b)
    bodies = [i for i, p in enumerate(initial) if p[-1] != '0']
    def metrics(poses):
        def away(i):
            return 1000 * math.hypot(poses[i][0] - float(initial[i][3]), poses[i][2] - float(initial[i][5]))
        return [max(away(i) for i in bodies), max(tilt(poses[i]) for i in bodies)]
    k, n = metrics(a), metrics(b)
    by_body = [1000 * math.dist(a[i][:3], b[i][:3]) for i in bodies]
    worst = bodies[by_body.index(max(by_body))]
    rotation, turned = max((rotation_difference(a[i], b[i]), i) for i in bodies)
    return dict(K=k, N=n, delta=[n[i] - k[i] for i in (0, 1)],
                max_body_mm=max(by_body), median_body_mm=median(by_body), body=worst,
                max_rotation_deg=rotation, max_rotation_body=turned,
                max_body_tilt_deg=max(abs(tilt(a[i]) - tilt(b[i])) for i in bodies))


def detailed(root, hashes):
    results = {}
    for s in SCENES[1:4]:
        initial = [l.split() for l in (root / 'inputs' / (s + '.txt')).read_text().splitlines() if l.startswith('body ')]
        assert all(int(p[1]) == i and p[-2] == 'density' for i, p in enumerate(initial))
        k, n = (detailed_poses(root, s, e, hashes) for e in 'KN')
        results[s] = {i: check_positions(initial, k[i], n[i]) for i in k}
    return results


def reference_traces(root):
    # Связать опыты по первым 600 кадрам без использования показаний часов.
    traces = {}
    for s in RUNS:
        traces[s] = dict(traces={})
        for e in 'KNB':
            base = 'quality' if s in STACK else 'replay'
            lines = (root / 'raw' / base / f'{s}-{e}.log').read_text().splitlines()
            prefix = [l for l in lines if l.startswith('{"frame":')][:600]
            traces[s]['traces'][e] = trace(prefix, 600)[1]
    return traces


def summarize(root, quality_only):
    hashes = {p: v for v, p in (l.split() for l in (root / 'results/sources.sha256').read_text().splitlines())}
    for s in SCENES:
        assert sha(root / 'inputs' / (s + '.txt')) == hashes['../kp-scenes/' + s + '.txt']
    scenes = reference_traces(root)
    result = dict(stacks=stacks(root, hashes), windows=windows(root, hashes, scenes),
                  diagnostics=diagnostics(root, scenes), detailed=detailed(root, hashes))
    if (root / 'first4/raw/jitter').is_dir():
        result['jitter_N4'] = jitter(root / 'first4')
    if any((root / 'raw/jitter').glob('*.log')):
        result['jitter_N5'] = jitter(root)
    if not quality_only:
        result['timing'] = timing(root, hashes)
        for s in RUNS:
            assert scenes[s]['traces'] == result['timing']['scenes'][s]['traces'], s
        result['stages'] = stages(root, hashes)
    return result


if __name__ == '__main__':
    import argparse
    command = argparse.ArgumentParser(description=__doc__)
    command.add_argument('root', type=Path)
    command.add_argument('--quality', action='store_true', help='сверить точность отдельно от часов')
    args = command.parse_args()
    print(json.dumps(summarize(args.root, args.quality), ensure_ascii=False, indent=2, allow_nan=False))
