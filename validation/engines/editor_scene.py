#!/usr/bin/env python3
"""Сцена редактора (JSON выгрузки kinetica-editor: тела с формами в осях тела, сочленения с точками и рамками в осях тел) —
в текст EDITOR_SCENE программ сравнения (common.h, editorScene): одна и та же геометрия для нашего движка и Box3D.

    python3 validation/engines/editor_scene.py сцена.json сцена.txt [--points points|pointsShared]

--points pointsShared — оболочки, общие для обоих движков (каждая укладывается в пределы Box3D: 128 вершин, граней, рёбер);
points — исходные (у Box3D часть их не строится). Коробка — оболочка из восьми углов, шар — шар. Плотность неподвижного тела — 0.
Сочленение — строка `joint вид a b anchor x y z axis x y z speed с strength F`: точка и главная ось — в мире в начале сцены, привод —
скорость тела b относительно a и наибольшая сила. В JSON редактора наоборот — его a движется относительно b (оба адаптера редактора
ставят первым b), поэтому номера в строке переставлены; ось — x рамки движимого тела, у обоих в начале сцены одна.
Группа тела (`group g`, не ноль) — тела одной группы друг с другом не сталкиваются.
"""
import argparse
import json
import math


def rotate(q, v):
    w, x, y, z = q
    tx, ty, tz = 2 * (y * v[2] - z * v[1]), 2 * (z * v[0] - x * v[2]), 2 * (x * v[1] - y * v[0])
    return [v[0] + w * tx + y * tz - z * ty, v[1] + w * ty + z * tx - x * tz, v[2] + w * tz + x * ty - y * tx]


def product(p, q):
    a, b, c, d = p
    e, f, g, h = q
    return [a * e - b * f - c * g - d * h, a * f + b * e + c * h - d * g, a * g - b * h + c * e + d * f, a * h + b * g - c * f + d * e]


def numbers(values):
    return " ".join(repr(float(v)) for v in values)


def part_lines(shape, points_key):
    placement = f"placement {numbers(shape['position'])} {numbers(shape['rotation'])}"
    if shape["kind"] == "sphere":
        return [f"part sphere radius {shape['radius']!r}", placement]
    if shape["kind"] == "box":
        hx, hy, hz = shape["halfExtents"]
        points = [[sx * hx, sy * hy, sz * hz] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]
    else:
        points = shape[points_key]
    return [f"part hull vertices {len(points)} radius 0", *(numbers(p) for p in points), placement]


def joint_line(joint, bodies):
    a, b = bodies[joint["a"]], bodies[joint["b"]]
    at = [p + r for p, r in zip(a["position"], rotate(a["rotation"], joint["anchorA"]))]
    other = [p + r for p, r in zip(b["position"], rotate(b["rotation"], joint["anchorB"]))]
    if math.dist(at, other) > 1e-6:
        raise SystemExit(f"сочленение {joint['id']}: точки тел расходятся на {math.dist(at, other):.2e} м")
    axis = rotate(product(a["rotation"], joint["frameA"]), [1, 0, 0])
    kind = {"hinge": "hinge", "fixed": "weld", "slider": "slider", "ball": "ball"}[joint["kind"]]
    speed, strength = (joint["motorSpeed"], joint["maxMotorForce"]) if joint["motor"] else (0, 0)
    return f"joint {kind} {joint['b']} {joint['a']} anchor {numbers(at)} axis {numbers(axis)} speed {speed!r} strength {strength!r}"


def convert(scene, points_key):
    bodies = scene["bodies"]
    lines = []
    for i, body in enumerate(bodies):
        if body["index"] != i or any(body["velocity"]) or any(body["spin"]):
            raise SystemExit(f"тело {i}: номер не по порядку или есть начальная скорость — формат их не несёт")
        materials = {(s["friction"], s["restitution"]) for s in body["shapes"]}
        if len(materials) != 1:
            raise SystemExit(f"тело {i}: у форм разное трение — формат держит одно на тело")
        friction, restitution = materials.pop()
        density = 0 if body["type"] == "static" else body["density"]
        group = f" group {body['group']}" if body.get("group", 0) else ""
        lines.append(f"body {i} position {numbers(body['position'])} orientation {numbers(body['rotation'])} "
                     f"friction {friction!r} restitution {restitution!r} density {density!r}{group}")
        for shape in body["shapes"]:
            lines += part_lines(shape, points_key)
    lines += [joint_line(joint, bodies) for joint in scene["joints"]]
    lines.append("world")
    return "\n".join(lines) + "\n"


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("scene")
    parser.add_argument("out")
    parser.add_argument("--points", default="pointsShared", choices=["points", "pointsShared"])
    args = parser.parse_args()
    with open(args.scene, encoding="utf-8") as file:
        text = convert(json.load(file), args.points)
    with open(args.out, "w", encoding="utf-8") as file:
        file.write(text)


if __name__ == "__main__":
    main()
