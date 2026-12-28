"""Показ сцены в браузере: движение считается заранее и записывается в одну страницу, которой не нужен интернет."""

import itertools
import json
import webbrowser
from pathlib import Path


def _rotated(q, v):
    """Вектор v, повёрнутый кватернионом q: v + 2w (u × v) + 2 u × (u × v)."""
    w, u = q[0], q[1:]
    t = [2 * c for c in _cross(u, v)]
    return [a + w * b + c for a, b, c in zip(v, t, _cross(u, t))]


def _cross(a, b):
    return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]


def _dot(a, b):
    return sum(x * y for x, y in zip(a, b))


def hull_triangles(points):
    """Треугольники выпуклой оболочки: такие тройки точек, что все остальные лежат по одну сторону."""
    size = max(abs(c) for point in points for c in point)
    triangles = []
    for a, b, c in itertools.combinations(points, 3):
        normal = _cross([y - x for x, y in zip(a, b)], [y - x for x, y in zip(a, c)])
        if _dot(normal, normal) < 1e-20 * size**4:
            continue  # точки на одной прямой
        sides = [_dot(normal, [y - x for x, y in zip(a, p)]) for p in points]
        tiny = 1e-9 * size**3
        if max(sides) <= tiny:
            triangles.append([a, b, c])
        elif min(sides) >= -tiny:
            triangles.append([a, c, b])
    return triangles


def to_body_axes(points, position, body):
    """Точки оболочки в осях тела: движок ставит начало в центр масс, а оси — вдоль главных осей инерции."""
    centre, q = body.position, body.orientation
    back = (q.w, -q.x, -q.y, -q.z)
    return [_rotated(back, [p + s - c for p, s, c in zip(point, position, centre)]) for point in points]


def write_page(shapes, frames, file):
    page = (Path(__file__).parent / "window.html").read_text(encoding="utf-8")
    data = json.dumps({"shapes": shapes, "frames": frames}, separators=(",", ":"))
    file = Path(file).resolve()
    file.write_text(page.replace("/*СЦЕНА*/", data), encoding="utf-8")
    return file


def open_page(file):
    if not webbrowser.open(file.as_uri()):
        print(f"откройте в браузере: {file}")
