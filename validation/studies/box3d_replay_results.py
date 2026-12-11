"""Сравнивает свежие площадки на тех же позах в мировой системе исходной сцены."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
from statistics import mean

from box3d_results import BOX, PROGRAMS, SCENES, check_samples, read_text, rounds


def digest(path):
    with path.open('rb') as stream:
        sha = hashlib.sha256()
        for block in iter(lambda: stream.read(1 << 20), b''):
            sha.update(block)
        return sha.hexdigest().upper()


def trace(path):
    return [s for s in read_text(path).splitlines() if s.startswith('{"frame":')]


def observations(control, replay, scene, program, phase, source):
    stem = source/phase/f'1-{scene}-{program}'
    base = replay/f'{scene}-{program}'
    meta = json.loads(read_text(stem.with_suffix('.json')))
    ctx = json.loads(read_text(base.with_suffix('.json')))
    check_samples(ctx['loads'])
    if any(ctx[k] != meta[k] for k in ('scene', 'program', 'scene_sha', 'exe_sha')):
        raise ValueError(f'другие параметры: {stem}')
    if ctx['result_sha'] != digest(base.with_suffix('.csv')) or ctx['pose_sha'] != digest(stem.with_suffix('.poses')):
        raise ValueError(f'поменялись позы или результат: {stem}')
    observed = trace(stem.with_suffix('.log'))
    if len(observed)!=600 or observed!=trace(control/'time'/f'1-{scene}-{program}.log'):
        raise ValueError(f'другая траектория: {stem}')
    rows = list(csv.DictReader(read_text(base.with_suffix('.csv')).splitlines()))
    if [int(r['frame']) for r in rows] != list(range(600)):
        raise ValueError(f'пропущен кадр: {base}')
    keys = ('original','matched','reference','original_matched','matched_reference')
    values = [tuple(int(r[k]) for k in keys) for r in rows]
    if any(min(v)<0 or v[3]>min(v[:2]) or v[4]>min(v[1:3]) for v in values):
        raise ValueError(f'число общих ключей: {base}')
    return values[0], [mean(column) for column in zip(*values[300:])]


def summarize(control, replay):
    images = json.loads(read_text(replay/'images.json'))
    programs = {'ours':images['trajectory'],'box':BOX}
    names = {}
    table = ['Среднее число свежих площадок за кадры 300–599. В ячейке сначала позы Kinetica, затем позы Box3D. '
             'В каждой паре столбец меняет только источник положений и ориентаций.', '',
             '| Сцена | K, исходные | K, вершины B | B, вершины B | Общих K исходные и K на вершинах B | Общих K и B на вершинах B |',
             '|---|---:|---:|---:|---:|---:|']
    for scenes, phase, root in ((SCENES[:7], 'overlap', control), (SCENES[7:], 'poses', replay)):
        rounds(root, phase, scenes, 1, programs, names)
        for s in scenes:
            a,b = [observations(control, replay, s, p, phase, root) for p in PROGRAMS]
            if a[0]!=b[0]:
                raise ValueError(f'разное начальное состояние: {s}')
            table.append('| '+s+' | '+' | '.join(f'{x:.1f} / {y:.1f}' for x,y in zip(a[1],b[1]))+' |')
    (replay/'counts.md').write_bytes(('\n'.join(table)+'\n').encode())


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('control',type=Path)
    parser.add_argument('replay',type=Path)
    args = parser.parse_args()
    summarize(args.control,args.replay)
