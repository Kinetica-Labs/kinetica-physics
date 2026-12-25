#!/usr/bin/env python3
"""Точные ответы трудных сцен (examples/scenes/HardScenes), посчитанные без движков.

Плоские постройки (лестница, карты, арка, свес) стоят, если в точках касания есть силы N >= 0, |T| <= mu N, уравновешивающие вес каждого
тела, — это задача линейного программирования; предел ищется делением пополам. Качение диска Эйлера — готовая формула. Нужны numpy и scipy;
печатает JSON.

    python3 validation/engines/hard_reference.py
"""
import json
import numpy as np
from scipy.optimize import linprog

G = 9.81


def stands(masses, contacts, mu):
    """masses — [(x, y, m)]; contacts — [(a, b, x, y, nx, ny)]: сила N вдоль n действует на b и против n на a, тело −1 — опора."""
    n = len(contacts)
    balance, weight = np.zeros((3 * len(masses), 2 * n)), np.zeros(3 * len(masses))
    for i, (_, _, m) in enumerate(masses):
        weight[3 * i + 1] = 1.0 * m
    for k, (a, b, x, y, nx, ny) in enumerate(contacts):
        for body, sign in ((a, -1.0), (b, 1.0)):
            if body < 0:
                continue
            rx, ry = x - masses[body][0], y - masses[body][1]
            for column, (fx, fy) in ((k, (nx, ny)), (n + k, (-ny, nx))):
                balance[3 * body, column] += sign * fx
                balance[3 * body + 1, column] += sign * fy
                balance[3 * body + 2, column] += sign * (rx * fy - ry * fx)
    cone = np.block([[-mu * np.eye(n), np.eye(n)], [-mu * np.eye(n), -np.eye(n)]])
    solved = linprog(np.zeros(2 * n), A_ub=cone, b_ub=np.zeros(2 * n), A_eq=balance, b_eq=weight,
                     bounds=[(0, None)] * n + [(None, None)] * n, method="highs")
    return solved.status == 0


def threshold(holds, low, high):
    """Граница между «не держит» (low) и «держит» (high)."""
    assert not holds(low) and holds(high)
    for _ in range(48):
        middle = (low + high) / 2
        low, high = (low, middle) if holds(middle) else (middle, high)
    return high


def polygon(points):
    """Центр и площадь многоугольника с обходом против часовой стрелки."""
    x, y = np.array(points).T
    cross = x * np.roll(y, -1) - np.roll(x, -1) * y
    area = cross.sum() / 2
    return ((x + np.roll(x, -1)) * cross).sum() / (6 * area), ((y + np.roll(y, -1)) * cross).sum() / (6 * area), abs(area)


def ladder_friction(angle, thickness):
    """Лестница длины 1 у гладкостенного угла: пол y = 0, стена x = 0, угол к полу angle; трение одно на полу и на стене."""
    along, across = np.array([-np.cos(angle), np.sin(angle)]), np.array([np.sin(angle), np.cos(angle)])
    centre = np.array([np.cos(angle) / 2 + thickness / 2 * np.sin(angle), np.sin(angle) / 2 + thickness / 2 * np.cos(angle)])
    foot, top = centre - along / 2 - thickness / 2 * across, centre + along / 2 - thickness / 2 * across
    contacts = [(-1, 0, foot[0], foot[1], 0, 1), (-1, 0, top[0], top[1], 1, 0)]
    return threshold(lambda mu: stands([(centre[0], centre[1], 1)], contacts, mu), 0.0, 2.0)


def card_house(levels, height, slope, foot, top, sheet, gap):
    """Предел трения домика: карта наклонена на угол с тангенсом slope, подошва foot, плоский верх top; перекрытие sheet — одно на этаж."""
    run = height * slope + top
    pitch, neck = 2 * run + gap, (foot - top) / slope
    masses, contacts, below = [], [], -1

    def add(points):
        masses.append(polygon(points))
        return len(masses) - 1

    for level in range(levels):
        pairs, base = levels - level, level * (height + sheet)
        apex, half = base + height, pitch * (pairs - 1) / 2
        tops = []
        for pair in range(pairs):
            middle = pitch * pair - half
            side = [(-run, 0), (foot - run, 0), (0, height - neck), (0, height), (-top, height)]
            left = add([(middle + x, base + y) for x, y in side])
            right = add([(middle - x, base + y) for x, y in side][::-1])
            contacts += [(left, right, middle, y, 1, 0) for y in (apex - neck, apex)]
            contacts += [(below, left, middle - x, base, 0, 1) for x in (run, run - foot)] + [(below, right, middle + x, base, 0, 1) for x in (run, run - foot)]
            tops += [(left, middle - top), (left, middle), (right, middle), (right, middle + top)]
        if pairs > 1:
            end = half + 0.01
            below = add([(-end, apex), (end, apex), (end, apex + sheet), (-end, apex + sheet)])
            contacts += [(card, below, x, apex, 0, 1) for card, x in tops]
    return threshold(lambda mu: stands(masses, contacts, mu), 0.0, 2.0)


def arch_thickness(stones, mu):
    """Полукруглая арка со средним радиусом 1 из stones клиньев: наименьшая толщина, при которой она стоит под своим весом."""
    def holds(thickness):
        inner, outer = 1 - thickness / 2, 1 + thickness / 2
        turn = np.pi * np.arange(stones + 1) / stones
        masses, contacts = [], []
        for k in range(stones):
            corners = [(r * np.cos(a), r * np.sin(a)) for r, a in ((inner, turn[k]), (outer, turn[k]), (outer, turn[k + 1]), (inner, turn[k + 1]))]
            masses.append(polygon(corners))
        for k in range(stones + 1):
            a, b = k - 1 if k > 0 else -1, k if k < stones else -1
            sign = 1.0 if k < stones else -1.0  # нормаль — в сторону тела, которое есть
            if b < 0:
                a, b = -1, stones - 1
            for r in (inner, outer):
                contacts.append((a, b, r * np.cos(turn[k]), r * np.sin(turn[k]), -sign * np.sin(turn[k]), sign * np.cos(turn[k])))
        return stands(masses, contacts, mu)
    return threshold(holds, 0.01, 0.5)


def overhang_share(boards):
    """Свес k-й сверху доски — share · L / 2k; доска длины 1 на столе с краем x = 0. Точный ответ — share = 1."""
    def holds(slack):
        share, edge, masses, contacts, edges = 2 - slack, 0.0, [], [], []
        for k in range(boards, 0, -1):
            edge += share / (2 * k)
            edges.append(edge)
        for i, right in enumerate(edges):
            masses.append((right - 0.5, 0.05 + 0.1 * i, 1))
            below = edges[i - 1] if i else 0.0
            contacts += [(i - 1, i, below, 0.1 * i, 0, 1), (i - 1, i, right - 1, 0.1 * i, 0, 1)]
        return stands(masses, contacts, 0.5)
    return 2 - threshold(holds, 0.5, 1.5)


def rolling_disc(radius, half, tilt):
    """Диск Эйлера: частота обхода ободом при неподвижном центре масс, рад/с (вывод — в HardScenes.cpp)."""
    across, along = radius**2 / 4 + half**2 / 3, radius**2 / 2
    sin, cos = np.sin(tilt), np.cos(tilt)
    return np.sqrt(G * radius * (radius * cos - half * sin) / (sin * (across * radius * cos - along * half * sin)))


if __name__ == "__main__":
    card = (0.2, np.tan(np.radians(25)), 0.011, 0.003, 0.01, 0.03)
    print(json.dumps({
        "ladder_mu": ladder_friction(np.radians(60), 0.02), "ladder_mu_thin": ladder_friction(np.radians(60), 1e-9),
        "ladder_mu_thin_formula": np.tan(np.radians(15)), "cards_mu": card_house(1, *card), "card_house_mu": card_house(4, *card),
        "arch25_thickness_mu0.8": arch_thickness(25, 0.8), "arch25_thickness_mu5": arch_thickness(25, 5.0),
        "arch201_thickness_mu5": arch_thickness(201, 5.0), "overhang8": overhang_share(8),
        "euler_disc_rate": rolling_disc(0.1, 0.01, np.radians(30)),
    }, ensure_ascii=False, indent=1))
