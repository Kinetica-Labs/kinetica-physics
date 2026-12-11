"""Стадии одного диагностического круга. Допуски скорости проверяются отдельными пятью кругами."""
import argparse
import csv
import re
from pathlib import Path
from statistics import mean
from box3d_results import SCENES, load_run, read_text

STAGES = ('поиск пар', 'точки контакта', 'подготовка пар', 'скорости', 'тёплый старт', 'толкание',
          'позиции', 'расслабление')
NATIVE_SEARCH = re.compile(r'^счётчики Box3D за кадр: контактов (\d+), в проходе точек (\d+), '
                           r'без поиска (\d+), поисков оси (\d+), из них по кэшу (\d+)', re.M)


def values(folder, scene):
    base = folder / "stages"
    ours = [list(map(float, line.split())) for line in read_text(base / f'1-{scene}-ours.stages').splitlines()]
    packed = list(csv.DictReader(read_text(base / f'1-{scene}-ours.packing').splitlines()))
    if len(ours) != 600 or any(len(row) != 14 for row in ours) or [int(x['frame']) for x in packed] != list(range(600)):
        raise ValueError(scene)
    native = read_text(base / f'1-{scene}-box.log')
    profile = {name.strip(): float(ms) for name, ms in re.findall(r'^стадия Box3D\s+(.+?)\s+([\d.]+) мс на кадр',native,re.M)}
    contacts = re.search(r'с точками (\d+), точек (\d+) ', native)
    if not set(STAGES).issubset(profile):
        raise ValueError(f'профиль Box3D {scene}: {tuple(profile)}')
    names = ('patches', 'rows', 'wide_patches', 'scalar_patches', 'recycled')
    counts = [mean(int(row[k]) for row in packed[300:]) for k in names]
    indices = (4, 5, 2, 6, 8, 3, 10)
    kin = [mean(row[k] for row in ours) for k in indices]
    box = [profile[STAGES[0]]+profile[STAGES[1]], *(profile[k] for k in STAGES[2:])]
    box_counts = contacts.groups() if contacts else ('—', '—')
    native_search = NATIVE_SEARCH.search(native)
    if not native_search:
        raise ValueError(f'счётчики поиска Box3D: {scene}')
    nonempty = [mean(int(row[k]) for row in packed) for k in ('patches', 'recycled')]
    empty = None
    if 'empty_again' in packed[0]:
        names = ('empty', 'empty_again', 'empty_then_points')
        values_by_frame = [tuple(int(row[k]) for k in names) for row in packed]
        previous = 0
        for current, again, with_points in values_by_frame:
            if min(current, again, with_points)<0 or again>current or again+with_points>previous:
                raise ValueError(f'несогласованные переходы пустых пар: {scene}')
            previous = current
        empty = [mean(column) for column in zip(*values_by_frame)]
    return kin, box, counts, box_counts, nonempty, native_search.groups(), empty


def summarize(folder):
    names = ('Поиск и контакты','Подготовка','Скорости','Прогрев','Нормали','Сдвиг','Релаксация')
    table = ['| Сцена | '+' | '.join(names)+' |','|---|'+'---:|'*len(names)]
    counts = ['| Сцена | Площадки K / B | Строки K / B | Строки решались по 8, % площадок | Перенос K, % площадок |',
              '|---|---:|---:|---:|---:|']
    search = ['Среднее за кадры 0–599. В первых двух столбцах Kinetica учтены решённые площадки с точками. '
              'В счётчиках переноса Box3D учтены также пары без точек. Счётчики Box3D округлены самим прибором.', '',
              '| Сцена | Площадки K | Перенесены K | Пустые K | Снова пустые K | Получили точки K | Пары B | В обработке B | Перенос B | SAT B | Попадания кэша SAT B |',
              '|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|']
    images, scenes = {}, {}
    for n, scene in enumerate(SCENES):
        for j in range(2):
            load_run(folder, 'stages', scene, ('ours','box')[(j+n)%2], 1, j, images, scenes)
        kin, box, (p, r, w, s, carried), (bp, br), (total, reused), native, empty = values(folder, scene)
        if abs(w+s-p)>1e-6:
            raise ValueError(scene)
        table.append('| '+scene+' | '+' | '.join(f'{a:.3f} / {b:.3f}' for a,b in zip(kin,box))+' |')
        counts.append(f'| {scene} | {p:.1f} / {bp} | {r:.1f} / {br} | {100*w/max(p,1):.1f} | {100*carried/max(p,1):.1f} |')
        prior = ['—']*3 if empty is None else [f'{v:.1f}' for v in empty]
        search.append(f'| {scene} | {total:.1f} | {reused:.1f} | '+' | '.join((*prior,*native))+' |')
    out = folder / 'tables'
    out.mkdir(exist_ok=True)
    for name, rows in (('phases',table),('packing',counts),('search-counts',search)):
        (out/(name+'.md')).write_bytes(('\n'.join(rows)+'\n').encode())


if __name__ == '__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root',type=Path)
    summarize(parser.parse_args().root)
