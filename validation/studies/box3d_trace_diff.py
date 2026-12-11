"""Сопоставляет напечатанные траектории двух сборок на всех кадрах формального опыта."""
import argparse
import hashlib
import tarfile
from pathlib import Path

from box3d_results import SCENES


def recorded(archive):
    traces, poses = {}, {}
    with tarfile.open(archive, 'r|gz') as raw:
        for member in raw:
            if not member.isfile():
                continue
            path = Path(member.name)
            phase = path.parent.name
            if phase not in ('time', 'long', 'overlap'):
                continue
            if path.suffix == '.poses':
                digest = hashlib.sha256()
                file = raw.extractfile(member)
                for chunk in iter(lambda: file.read(262144), b''):
                    digest.update(chunk)
                poses[member.name] = digest.digest()
            if path.suffix != '.log':
                continue
            digest = hashlib.sha256()
            count = 0
            for line in raw.extractfile(member):
                if line.startswith(b'{"frame":'):
                    if not line.startswith(b'{"frame":'+str(count).encode()+b','):
                        raise ValueError(f'frame sequence: {member.name}')
                    count += 1
                    digest.update(line.rstrip() + b'\n')
            if count != (1200 if phase == 'long' else 600):
                raise ValueError(f'incomplete trace: {member.name}')
            traces[member.name] = digest.digest()
    return traces, poses


def compare(first, second):
    a, pa = recorded(first)
    b, pb = recorded(second)
    rows = ['| Сцена | Совпавшие следы K | Совпавшие следы Box3D | Совпадение файлов поз K / Box3D |',
            '|---|---:|---:|---|']
    for i, scene in enumerate(SCENES):
        extra = 'overlap' if i < 7 else 'long'
        cells, files = [], []
        for engine in ('ours', 'box'):
            samples = [f'time/{r}-{scene}-{engine}.log' for r in range(1, 6)]
            samples.append(f'{extra}/1-{scene}-{engine}.log')
            same = sum(a[k] == b[k] for k in samples)
            cells.append(f'{same}/{len(samples)}')
            if i < 7:
                key = f'overlap/1-{scene}-{engine}.poses'
                files.append('да' if pa[key] == pb[key] else 'нет')
        rows.append('| '+' | '.join([scene,*cells,' / '.join(files) if files else '—'])+' |')
    return '\n'.join(rows)+'\n'


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('first', type=Path)
    parser.add_argument('second', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    args.output.write_bytes(compare(args.first, args.second).encode())
