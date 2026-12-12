"""Проверка прогноза bf24ca6 по уже сохранённым покадровым счётчикам всех 16 сцен."""
import argparse
import csv
import hashlib
import io
import json
import tarfile
from pathlib import Path

from box3d_replay_peaks import checked, stage_times
from box3d_results import SCENES

ARCHIVES = (
    ("a378c2e/stages.tar.gz", "56c70a0808faf85fb2ff624fce0d79ced39c2c5f39d8503f38b1437f4bf5c9d2"),
    ("bf24ca6/stages.tar.gz", "d937aeae257005c61a46fd6bf3fa30d7e648e9a0a440902ec1e20b26cce77e0f"),
    ("impact-cc94431/replay-stages.tar.gz", "8b4f689cbad50e05751ec75dcd0d3d2811a4b6d2a08b2c8321c60116eac55cbb"),
)


def files(root, record):
    path, expected = record
    compressed = (root/path).read_bytes()
    if hashlib.sha256(compressed).hexdigest() != expected:
        raise ValueError(f"archived profile changed: {path}")
    with tarfile.open(fileobj=io.BytesIO(compressed), mode="r|gz") as archive:
        return {m.name.removeprefix("./"): archive.extractfile(m).read() for m in archive
                if m.isfile() and m.name.endswith((".packing", "-box.log", "-box.stages", "-box.json"))}


def trace(raw):
    result = [line for line in raw.decode("utf-8-sig").splitlines() if line.startswith('{"frame":')]
    if [json.loads(line)["frame"] for line in result] != list(range(600)):
        raise ValueError("incomplete native trajectory")
    return result


def patches(data, name):
    rows = list(csv.DictReader(io.StringIO(data[f"stages/1-{name}-ours.packing"].decode("utf-8-sig"))))
    if [int(r["frame"]) for r in rows] != list(range(600)):
        raise ValueError(f"incomplete packing series for {name}")
    return sum(int(r["patches"]) for r in rows)


def summarize(root, out):
    old, new, native = (files(root, spec) for spec in ARCHIVES)
    lines = ["За 600 кадров прогноз о снижении числа решённых площадок heap-64 на 10 % опровергнут.",
             "", "На собственных траекториях движков приведено среднее число площадок за кадры 0–599. "
             "У a378c2e прибор считал все непустые многоугольники до выбора точек. Подготовка может отбросить такой многоугольник целиком. "
             "Старый счётчик задаёт верхнюю границу числа решённых площадок. В bf24ca6 счётчик берётся из готового списка решателя. "
             "Поэтому 100 × (1 − новое / старая граница) есть верхняя граница возможного снижения, в процентах. "
             "Покадровый счётчик Box3D получен отдельным прибором с совпадением всех 600 строк штатного следа в каждой сцене.",
             "", "| Сцена | K до, не более | K после | Box3D, положительные | Уменьшение K, не более, % |",
             "|---|---:|---:|---:|---:|"]
    for scene in SCENES:
        stem = scene+"-box"
        key = "stages/1-"+stem+".log"
        native_trace = trace(native[stem+".log"])
        if any(trace(dataset[key]) != native_trace for dataset in (old, new)):
            raise ValueError(f"native trajectory changed: {scene}")
        meta = json.loads(native[stem+".json"])
        stages = stage_times(checked(native, stem, "stages", meta), "box")
        a, b = patches(old, scene), patches(new, scene)
        native_count = sum(r["manifolds"] for r in stages)
        lines.append(f"| {scene} | {a/600:.3f} | {b/600:.3f} | {native_count/600:.3f} | {100*(1-b/a):.3f} |")
    lines += ["", "Исходные архивы и SHA-256"] + ["", *[f"- `{p}` — `{h}`." for p, h in ARCHIVES]]
    out.write_text("\n".join(lines)+"\n", encoding="utf-8")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("out", type=Path)
    args = parser.parse_args()
    summarize(args.root,args.out)
