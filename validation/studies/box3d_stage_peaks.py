"""Сопоставляет номера кадров в трёх записях. Стадии относятся только к записавшему их прогону."""
import argparse
import csv
import hashlib
import io
import json
import tarfile
from pathlib import Path

from box3d_results import SCENES, check_samples

STAGES = ('поиск', 'подготовка', 'скорости', 'прогрев', 'нормали', 'сдвиг', 'релаксация', 'публикация')
COLUMNS = (4, 5, 2, 6, 8, 3, 10, 11)


def content(archive, name):
    file = archive.extractfile(name)
    if file is None:
        raise ValueError(name)
    return file.read()


def old_frames(archive, scene, engine):
    stem = './' + scene + '-' + engine
    meta = json.loads(content(archive, stem+'.json').decode('utf-8-sig'))
    check_samples(meta['loads'])
    source = content(archive, stem+'.csv')
    if hashlib.sha256(source).hexdigest().upper() != meta['csv_sha'] or meta['affinity'] != 8192:
        raise ValueError(stem)
    rows = [r for r in csv.reader(io.StringIO(source.decode('utf-8-sig'))) if r[0] == 'fp']
    if len(rows)!=600 or any(int(r[1])!=i for i,r in enumerate(rows)):
        raise ValueError(stem)
    if engine=='flush' and any(int(r[3]) & 0x8040 != 0x8040 for r in rows):
        raise ValueError('FTZ и DAZ должны быть включены')
    return [float(row[5]) for row in rows]


def stage_frames(archive, scene):
    stem = 'stages/1-'+scene+'-ours'
    meta = json.loads(content(archive, stem+'.json').decode('utf-8-sig'))
    check_samples(meta['loads'])
    stages = [list(map(float,l.split())) for l in content(archive,stem+'.stages').splitlines()]
    if len(stages)!=600 or any(len(row)!=14 or min(row)<0 for row in stages):
        raise ValueError(stem)
    return stages


def table(root):
    metrics = ('old_ftz_ms','old_box_ms','a378c2e_ms','c0b4036_ms')
    fields = ('scene','frame',*metrics,*STAGES)
    rows,summary,selected = [],[],[]
    with (tarfile.open(root/'impact-cc94431/probes.tar.gz') as fp,
          tarfile.open(root/'a378c2e/stages.tar.gz') as first,
          tarfile.open(root/'c0b4036/stages.tar.gz') as second):
        for scene in SCENES:
            old,b = (old_frames(fp,scene,engine) for engine in ('flush','box'))
            a,c = (stage_frames(archive,scene) for archive in (first,second))
            late = range(300,600)
            old_top = sorted(late,key=old.__getitem__,reverse=True)[:4]
            totals = [[sum(v[:12]) for v in snapshot] for snapshot in (a,c)]
            ranks = [sorted(late,key=values.__getitem__,reverse=True)[:4] for values in totals]
            summary.append((scene, *(', '.join(map(str,numbers)) for numbers in (old_top,*ranks)),
                            len(set(old_top)&set(ranks[0])),len(set(old_top)&set(ranks[1]))))
            for i in range(600):
                row = [scene,i,old[i],b[i],totals[0][i],totals[1][i],*(c[i][j] for j in COLUMNS)]
                rows.append(row)
                if scene=='stack-pyr385' and i in old_top:
                    selected.append(row)
    out = root/'c0b4036/tables'
    with (out/'stage-peaks.csv').open('w',newline='') as f:
        w=csv.writer(f,lineterminator='\n');w.writerow(fields)
        for row in rows: w.writerow([*row[:2],*(f'{x:.4f}' for x in row[2:])])
    report=['Среди кадров 300–599 выбраны четыре наибольших по длительности. У cc94431 таймер охватывал весь шаг, '
            'у a378c2e и c0b4036 он накапливал стадии. Номер кадра начинается с нуля.','',
            '| Сцена | cc94431 FTZ | a378c2e | c0b4036 | Совпало с cc94431 у a378c2e | Совпало с cc94431 у c0b4036 |',
            '|---|---|---|---|---:|---:|']
    report += ['| '+' | '.join(map(str,row))+' |' for row in summary]
    report += ['','На stack-pyr385 все длительности ниже указаны в мс. Стадии в последних восьми столбцах измерены в прогоне c0b4036.','',
               '| Кадр | cc94431 FTZ | Box3D | a378c2e | c0b4036 | '+' | '.join(STAGES)+' |',
               '|---:|'+'---:|'*(4+len(STAGES))]
    report += ['| '+str(row[1])+' | '+' | '.join(f'{x:.3f}' for x in row[2:])+' |' for row in selected]
    report += ['','Покадровые стадии у четырёх исторических выбросов cc94431 не записаны. Разбивка другого запуска '
               'показывает воспроизводимость номера и цены кадра. По ней нельзя приписать избыточное время исходного запуска конкретной стадии.']
    (out/'stage-peaks.md').write_text('\n'.join(report)+'\n')


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root',type=Path)
    table(parser.parse_args().root)
