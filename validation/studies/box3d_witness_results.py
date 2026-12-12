"""Проверка при этом же входе прежних 600 строк счётчиков и свидетелей геометрии на 16 сценах."""
import argparse
import csv
import hashlib
import json
import math
from collections import Counter
from pathlib import Path

from box3d_results import PROGRAMS, SCENES


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest().upper()


def projections(counts):
    """Те же мощности множеств и пересечений, что в исходном compare-pose-contacts."""
    return [sum(n for mask, n in enumerate(counts) if mask & wanted == wanted)
            for wanted in (1, 2, 4, 3, 6)]


def vectors(point, normal):
    a, b = point['world_a_m'], point['world_b_m']
    return sum((q-p)*n for p, q, n in zip(a, b, normal)) - point['gap_m']


def check_geometry(g, native, positive, totals):
    rows = g['points']
    if len(rows) != g['fresh_points'] or g['collected'] is not positive:
        raise ValueError('числа точек и маска задают разные результаты')
    if positive != (g['candidate'] and bool(rows)):
        totals['collector_disagrees'] += 1
    if not native and g['collected_points'] > 0 and g['collected_points'] != len(rows):
        totals['collector_disagrees'] += 1
    hulls = g['shape_a'] == g['shape_b'] == 'hull'
    if native and hulls and g['sat_raw']['hit']:
        raise ValueError('запрос получил использованный ранее SAT-кэш')
    for p in rows:
        if not math.isfinite(p['gap_m']):
            raise ValueError('неконечный зазор')
        if native:
            if len(p['raw_feature']) != 4 or len(p['world_mid_m']) != 3:
                raise ValueError('потерян признак Box3D')
        elif hulls:
            error = abs(vectors(p, g['world_normal']))
            if not math.isfinite(error):
                raise ValueError('неконечная невязка')
            totals['max_gap_error_m'] = max(totals['max_gap_error_m'], error)
            totals['gap_failures'] += error > 1e-9
            totals['hull_witnesses'] += p['feature'] == 0x20000000


def check_sample(sample, totals):
    geoms = [sample[k] for k in ('original', 'matched', 'native')]
    key = sample['key']
    if len(key) != 4 or min(key) < 0 or key[0] >= key[1]:
        raise ValueError('не канонический ключ')
    for bit, g in enumerate(geoms):
        check_geometry(g, bit == 2, bool(sample['mask'] & (1 << bit)), totals)
    for name, k in zip(('original', 'matched'), geoms[:2]):
        b = geoms[2]
        if k['candidate'] and b['candidate'] and bool(k['fresh_points']) != bool(b['fresh_points']):
            totals[name+'_narrow'] += 1
        if k['fresh_points'] and not k['candidate']:
            totals[name+'_culled'] += 1
    if geoms[2]['fresh_points'] and not geoms[2]['candidate']:
        totals['native_culled'] += 1


def read_series(frozen, output, stem):
    base = frozen / (stem+'.csv')
    replay = output / (stem+'.csv')
    if sha(base) != sha(replay):
        raise ValueError(f'{stem}: счётчики отличаются от прежнего прибора')
    groups = [json.loads(v) for v in (output / (stem+'.jsonl')).read_text(encoding='utf-8-sig').splitlines()]
    with replay.open(encoding='utf-8-sig', newline='') as f:
        oracle = list(csv.DictReader(f))
    if len(groups) != 600 or len(oracle) != 600:
        raise ValueError(f'{stem}: незавершённый ряд')
    totals, seen = Counter(), set()
    first = {}
    for frame, (g, q) in enumerate(zip(groups, oracle)):
        counts = g['mask_counts']
        cols = ('original', 'matched', 'reference', 'original_matched', 'matched_reference')
        if (len(counts) != 8 or counts[0] != 0 or min(counts) < 0 or
                frame != g['frame'] or frame != int(q['frame']) or projections(counts) != [int(q[c]) for c in cols]):
            raise ValueError(f'{stem} {frame}: множества не воспроизводят счётчики')
        expect = [n for n in range(1, 8) if counts[n] and (frame in (0, 299, 599) or n not in seen)]
        if [p['mask'] for p in g['samples']] != expect:
            raise ValueError(f'{stem} {frame}: выборка свидетелей')
        for sample in g['samples']:
            mask = sample['mask']
            if sample['first_seen'] != (mask not in seen):
                raise ValueError(f'{stem} {frame}: первый кадр класса')
            totals['selected'] += 1
            check_sample(sample, totals)
            first.setdefault(mask, (frame, sample['key']))
            seen.add(mask)
    return totals, first


def report(frozen, output):
    lines = ['Сравнение свежей геометрии в начале кадра. Кадр 0 использует начальную сцену, кадр N — полные позы '
             'после кадра N−1. Проверены обе траектории каждой сцены и все 600 строк счётчиков. Числа в паре '
             'относятся к траекториям Kinetica и Box3D в этом порядке. Число обнаруженных примеров относится только '
             'к выбранным ключам.', '',
             '| Сцена | Выбрано ключей | Бруски пересеклись, свежие площадки разошлись, входные K / B¹ | '
             'То же на вершинах B | Положительный свежий запрос вне брусков² | Расхождение со сборщиком³ | '
             'Строки ближайших точек K, оболочка/оболочка | Невязка зазора > 1 нм, точек | Наибольшая невязка, нм |',
             '|---|---:|---:|---:|---:|---:|---:|---:|---:|']
    raw = {}
    for scene in SCENES:
        values = []
        for program in PROGRAMS:
            stem = scene+'-'+program
            stats, first = read_series(frozen, output, stem)
            raw[stem] = {'stats': dict(stats), 'first': first, 'counts_sha256': sha(output/(stem+'.csv')),
                         'witness_sha256': sha(output/(stem+'.jsonl'))}
            values.append((stats['selected'], stats['original_narrow'], stats['matched_narrow'],
                           sum(stats[v+'_culled'] for v in ('original', 'matched', 'native')),
                           stats['collector_disagrees'], stats['hull_witnesses'], stats['gap_failures'],
                           f"{stats['max_gap_error_m']*1e9:.5g}"))
        lines.append('| '+scene+' | '+' | '.join(f'{k} / {b}' for k, b in zip(*values))+' |')
    lines += ['', '¹ Для исходных K и B на одних позах. В следующей колонке обе оболочки собраны из вершин Box3D.',
              '² У K воспроизведено постоянное дерево прокси, у Box3D проверены те же расширенные бруски разового запроса. '
              '³ В этой колонке положительный результат сборщика сопоставлен с пересечением кандидата и положительного '
              'запроса; у K дополнительно проверено число точек положительной площадки.', '',
              'Маски в исходных JSONL используют биты 1 для исходных K, 2 для K на вершинах Box3D и 4 для Box3D. '
              'В каждом непустом классе записан лексикографически первый ключ на первом непустом кадре и на 0, 299, 599. '
              'Каждая строка также содержит мощности всех семи классов. Зазоры приведены в метрах, отрицательный знак '
              'означает проникновение. У K массив faces содержит все грани владельца, согласующиеся с мировой нормалью '
              'и всеми опорными точками в пределах 1 нм. Пустой список означает отсутствие однозначной привязки. '
              'У B поле sat_raw — непосредственно возвращённый SAT-кэш, type=0 означает, что ось в него не записана. '
              'У B raw_feature хранит исходную четвёрку владельцев и индексов в порядке запроса, query_a указывает его первое тело.']
    (output/'witnesses.md').write_text('\n'.join(lines)+'\n', encoding='utf-8')
    (output/'witnesses.json').write_text(json.dumps(raw, ensure_ascii=False, indent=2)+'\n', encoding='utf-8')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('frozen', type=Path, help='каталог предыдущего инструмента с 32 CSV по 600 кадров')
    parser.add_argument('output', type=Path, help='отдельный каталог с новыми CSV и одноимёнными JSONL')
    args = parser.parse_args()
    report(args.frozen, args.output)
