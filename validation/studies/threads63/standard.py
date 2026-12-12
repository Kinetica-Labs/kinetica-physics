"""Полные сцены K и M. Для проверки ответа исключаются только показания часов."""
import csv
import json
from pathlib import Path


root = Path('raw/standard')


def states(name):
    path = root / (name+'.jsonl')
    rows = [json.loads(line) for line in path.read_text().splitlines()]
    assert len(rows) == 21
    for row in rows:
        del row['ms_per_frame'], row['slowest_ms']
        assert row['frames'] == row['frames_planned']
    print(name, len(rows), sum(r['ok'] for r in rows), [r['scene'] for r in rows if not r['ok']])
    return rows, (root / (name+'.jsonl.shapes.jsonl')).read_bytes()


assert states('old') == states('scenes')
base = states('M-base')
for n in (1, 4, 12):
    assert states(f'M-{n}') == base
    memory = (root / f'M-{n}').read_text().splitlines()[1:]
    assert len(memory) == 21 and all(row.split()[1] == '60' for row in memory)
with (root/'slope.csv').open() as stream:
    data = list(csv.DictReader(stream))
    assert [int(r['frame']) for r in data] == list(range(1,61))
    print('slope, первое превышение', next(r for r in data if abs(float(r['error_mm']))>float(r['bound_mm'])))
