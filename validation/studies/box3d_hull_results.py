"""Парный опыт на фактических вершинах эталона. Перекрытие всех участников по исходным оболочкам."""
import argparse
import json
import re
from pathlib import Path

from box3d_results import BOX, SCENES, read_text, rounds


def compare(control, matched):
    images = json.loads(read_text(matched / "images.json"))
    inputs = {}
    registries = [{"ours": images[k], "box": BOX} for k in ("control", "matched")]
    rows = ["| Сцена | Кадр | Величина | Исходные | Вершины Box3D | Box3D |", "|---|---:|---|---:|---:|---:|"]
    for phase, scenes in (("overlap", SCENES[:7]), ("long", SCENES[7:])):
        groups = [rounds(root, phase, scenes, 1, ids, inputs, realized_hulls=(root == matched))
                  for root, ids in zip((control, matched), registries)]
        for scene in scenes:
            full, same = [g[scene, "ours", 1] for g in groups]
            a, b = [g[scene, "box", 1] for g in groups]
            if a[1:3] != b[1:3] or a[4] != b[4]:
                raise ValueError(f"Box3D trace or oracle differed: {scene}")
            if phase == "overlap":
                rows.append(f"| {scene} | 0–599 | Глубина, мм | {full[2]:.4f} | {same[2]:.4f} | {a[2]:.4f} |")
            else:
                for i, frame in ((4, 599), (1, 1199)):
                    cells = [f"{r[i]['away_mm']:.4f} / {r[i]['tilt_deg']:.4f}" for r in (full, same, a)]
                    rows.append(f"| {scene} | {frame} | Уход, мм / наклон, ° | "+" | ".join(cells)+" |")
    text = read_text(matched / "overlap/1-heap-8-ours.err")
    mass = re.search(r"(?m)^geometry body=4 mass_kg=([\d.]+)", text)
    if not mass:
        raise ValueError("нет массы тела 4")
    rows.extend(("", f"Масса тела 4 в опыте на принятых Box3D вершинах равна {float(mass[1]):.9f} кг."))
    (matched / "quality.md").write_bytes(("\n".join(rows)+"\n").encode())


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("control", type=Path)
    p.add_argument("matched", type=Path)
    args = p.parse_args()
    compare(args.control, args.matched)
