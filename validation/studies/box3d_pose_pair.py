"""Разделяющие оси двух выпуклых оболочек по записанным позам. Геометрия в метрах, вывод в мм."""
import argparse
import csv
import sys
from pathlib import Path
import numpy as np
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation


def rotation(q):
    return Rotation.from_quat(np.roll(q, -1)).as_matrix()


def hulls(path):
    lines = iter(path.read_text().splitlines())
    result = {}
    for line in lines:
        words = line.split()
        if not words:
            continue
        if words[0] == 'body':
            body, part = int(words[1]), 0
        elif words[:2] == ['part', 'hull']:
            n = int(words[words.index('vertices') + 1])
            vertices = np.array([list(map(float, next(lines).split())) for _ in range(n)])
            placement = next(lines).split()
            if placement[0] != 'placement' or len(placement) != 8:
                raise ValueError('missing hull placement')
            pose = np.array(placement[1:], dtype=float)
            result[body, part] = vertices @ rotation(pose[3:]).T + pose[:3]
            part += 1
    return result


def axes(vertices):
    hull = ConvexHull(vertices)
    normals = hull.equations[:, :3]
    edges = set()
    for tri, adjacent, normal in zip(hull.simplices, hull.neighbors, normals):
        for j, neighbor in enumerate(adjacent):
            if normal @ normals[neighbor] < 1 - 1e-9:
                edges.add(tuple(sorted((tri[(j+1) % 3], tri[(j+2) % 3]))))
    return vertices, normals, np.array([vertices[b] - vertices[a] for a, b in sorted(edges)])


def world(shape, pose):
    vertices, normals, edges = shape
    matrix = rotation(pose[3:])
    return vertices @ matrix.T + pose[:3], normals @ matrix.T, edges @ matrix.T


def gap_mm(a, b):
    va, na, ea = a
    vb, nb, eb = b
    directions = np.vstack((na, nb, np.cross(ea[:, None, :], eb[None, :, :]).reshape(-1, 3)))
    norms = np.linalg.norm(directions, axis=1)
    active = norms > 1e-9
    directions = directions[active] / norms[active, None]
    x, y = va @ directions.T, vb @ directions.T
    return 1000 * np.maximum(y.min(0) - x.max(0), x.min(0) - y.max(0)).max()


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('scene', type=Path)
    p.add_argument('ours', type=Path)
    p.add_argument('box', type=Path)
    p.add_argument('--pair', type=int, nargs=4, required=True, metavar=('A','B','PART_A','PART_B'))
    p.add_argument('--frames', type=int, nargs=2, required=True, metavar=('FIRST','LAST'))
    args = p.parse_args()
    a, b, pa, pb = args.pair
    first, last = args.frames
    source = hulls(args.scene)
    side_a, side_b = axes(source[a, pa]), axes(source[b, pb])
    poses = [np.loadtxt(file, max_rows=last+1).reshape(last+1, -1, 7) for file in (args.ours, args.box)]
    out = csv.writer(sys.stdout, lineterminator='\n')
    out.writerow(['frame','ours_gap_mm','box_gap_mm','origin_delta_A_mm','origin_delta_B_mm'])
    for i in range(first, last+1):
        gaps = [gap_mm(world(side_a, frames[i, a]), world(side_b, frames[i, b])) for frames in poses]
        deltas = [1000*np.linalg.norm(poses[0][i, k, :3]-poses[1][i, k, :3]) for k in (a,b)]
        out.writerow([i, *(round(value, 6) for value in gaps+deltas)])
