#!/usr/bin/env python3
"""Тела друг в друге в конечном состоянии сцены карты — по позам кусков, без счётчиков движка.

Вход — файлы `KP_POSES=файл build/gpu/gpu-cubes ...` (строка на кусок: номер, тело, подвижный ли, вершин формы, центр, поворот
w x y z, полуразмеры охвата). Для каждой пары кусков разных тел — глубина взаимного проникновения их брусков: наименьшее
перекрытие по 15 осям (три оси каждого бруска и девять векторных произведений). Оцениваются пары брусков (8 вершин): у них
глубина точная; пары с иными оболочками пропускаются. Счётчик движка «точек глубже 5 мм» видит
только пары, у которых есть контакт: тела, потерявшие его, он не считает (H148, H149) — этот прибор считает.

Запуск (на стенде, нужен numpy): python validation/studies/interpenetration.py позы.txt [ещё.txt ...]
"""
import collections
import sys

import numpy as np


def rotation(q):
    """Столбцы — оси куска в мире."""
    w, x, y, z = q.T
    return np.stack([np.stack([1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)], -1), np.stack([2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)], -1),
                     np.stack([2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)], -1)], -2)


def depth(pa, Ra, ha, pb, Rb, hb):
    """Наименьшее перекрытие брусков по 15 осям, м; не больше нуля — разделены."""
    t, best = pb - pa, np.full(len(pa), np.inf)
    for a in [Ra[:, :, k] for k in range(3)] + [Rb[:, :, k] for k in range(3)] + [np.cross(Ra[:, :, i], Rb[:, :, j]) for i in range(3) for j in range(3)]:
        n = np.linalg.norm(a, axis=1)
        ok = n > 1e-6
        a = a / np.where(ok, n, 1)[:, None]
        reach = sum((ha[:, k] * np.abs(np.einsum("ij,ij->i", Ra[:, :, k], a)) + hb[:, k] * np.abs(np.einsum("ij,ij->i", Rb[:, :, k], a))) for k in range(3))
        best = np.where(ok, np.minimum(best, reach - np.abs(np.einsum("ij,ij->i", t, a))), best)
    return best


def candidates(pos, body, moving, cell):
    """Пары подвижных кусков разных тел из соседних ячеек сетки."""
    grid = collections.defaultdict(list)
    for i in np.nonzero(moving)[0]:
        grid[tuple(np.floor(pos[i] / cell).astype(int))].append(i)
    first, second = [], []
    for (x, y, z), items in grid.items():
        for other in (grid.get((x + dx, y + dy, z + dz)) for dx in (-1, 0, 1) for dy in (-1, 0, 1) for dz in (-1, 0, 1)):
            for i in items:
                for j in other or ():
                    if i < j and body[i] != body[j]:
                        first.append(i), second.append(j)
    return np.array(first), np.array(second)


def measure(path):
    """Пары брусков разных тел: глубины проникновения, мм, и по паре — тела, высота, полуразмеры."""
    d = np.loadtxt(path)
    body, moving, box, pos, half = d[:, 1].astype(int), d[:, 2] > 0, d[:, 3] == 8, d[:, 4:7], d[:, 11:14]
    R = rotation(d[:, 7:11])
    i, j = candidates(pos, body, moving, 2 * np.linalg.norm(half[moving], axis=1).max())
    exact = box[i] & box[j]
    i, j = i[exact], j[exact]
    return 1000 * depth(pos[i], R[i], half[i], pos[j], R[j], half[j]), body[i], body[j], pos[i, 1], half[i], half[j]


def report(path):
    mm, first, second, height, halfA, halfB = measure(path)
    print(f"{path}: пары брусков: глубже 5 мм — {int((mm > 5).sum())}, 10 мм — {int((mm > 10).sum())}, 20 мм — {int((mm > 20).sum())}; наибольшая {mm.max():.1f} мм")
    for k in np.argsort(-mm)[:8]:
        if mm[k] > 10:
            print(f"    тела {first[k]} и {second[k]}: {mm[k]:.1f} мм, высота {height[k]:.2f} м, полуразмеры {halfA[k].round(3).tolist()} и {halfB[k].round(3).tolist()}")


if __name__ == "__main__":
    for file in sys.argv[1:]:
        report(file)
