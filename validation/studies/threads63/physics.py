"""Показания общей линейки stress на двух сценах с 1000 кубами."""
import csv
from pathlib import Path


def observe(path):
    with Path(path).open() as stream:
        rows = list(csv.DictReader(stream))
    assert [int(r['frame']) for r in rows] == list(range(121))
    assert all(int(r['asleep']) == 0 for r in rows)
    return rows


def report(scene, n, engine, path, base):
    rows = observe(path)
    reference = observe(base)
    assert rows == reference
    measures = ['floor_mm', 'pair_mm', 'com_y_m', 'energy_J']
    delta = [max(abs(float(r[k])-float(old[k])) for r,old in zip(rows,reference)) for k in measures]
    depths = [max(float(r[k]) for r in rows) for k in measures[:2]]
    error = max(float(r['ballistic_mm']) for r in rows[1:13]) if scene == 'rain1000' else ''
    return (scene, n, engine, *depths, error, rows[-1]['com_y_m'], rows[-1]['energy_J'], *delta)


with Path('raw/verified/physics.csv').open('w', newline='') as stream:
    writer = csv.writer(stream)
    writer.writerow(('scene n engine max_floor_mm max_pair_mm max_ballistic_mm final_y_m final_J '
                     'delta_floor_mm delta_pair_mm delta_y_m delta_J').split())
    for name in ('rain1000', 'pyramid1000'):
        for workers in (1, 4, 12):
            writer.writerow(report(name, workers, 'M', f'raw/verified/normal-{workers}/{name}.csv',
                                   f'raw/base/{name}.csv'))
        writer.writerow(report(name, 1, 'Btime', f'raw/full/Btime-{name}.csv', f'raw/full/B-{name}.csv'))
