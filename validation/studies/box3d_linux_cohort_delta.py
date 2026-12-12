"""Разложение прогноза по n и c на проверочной сцене, по уже сохранённым таблицам."""
import argparse
import csv
from collections import defaultdict
from pathlib import Path
from statistics import mean

from box3d_atom_results import ENGINES, FRAMES, ROUNDS
from box3d_linux_atoms import spelling, write_csv
from box3d_linux_cohorts import FEATURES, PASSES


def read(path):
    with path.open(newline="") as f: return list(csv.DictReader(f))


def decompose(norms,prices,k,runs):
    s,q,model=k
    factors=FEATURES if model=="cohorts_lanes_scalar" else ("geometric_rows",)
    records=[]
    for i,f in enumerate(factors):
        nk,nb=(norms[s,q,p][f]*PASSES/FRAMES for p in ENGINES)
        ck,cb=(prices[s,p,model][i] for p in ENGINES)
        work=(nk-nb)*cb/1e6
        cost=nk*(ck-cb)/1e6
        records.append((s,q,model,f,nk,nb,ck,cb,work,cost,work+cost))
    predicted=sum(r[-1] for r in records)
    check,errors=[],[]
    for circle in ROUNDS:
        rows=runs[s,q,model,circle]
        if len(rows)!=FRAMES: raise ValueError(f"missing 600 paired predictions: {k}/{circle}")
        check.append(mean(float(row["k_predicted_ms"])-float(row["b_predicted_ms"]) for row in rows))
        errors.append(mean(abs(float(row["delta_error_ms"])) for row in rows))
    if max(abs(c-predicted) for c in check)>1e-9: raise ValueError(f"model factor balance differs from original prediction: {k}")
    return records,(sum(r[-3] for r in records),sum(r[-2] for r in records),predicted,spelling(errors))


def calculate(folder):
    norm=defaultdict(lambda:defaultdict(int))
    for row in read(folder/"cohort-counts.csv"):
        counts=norm[row["scene"],row["source"],row["engine"]]
        for f in FEATURES: counts[f]+=int(row[f])
        counts["geometric_rows"]+=int(row[FEATURES[0]])+int(row[FEATURES[1]])
    prices={}
    for r in read(folder/"cohort-prices.csv"):
        fields=("geometric_or_shared_ns","one_sided_ns","padding_ns","scalar_premium_ns")
        prices[r["held_scene"],r["engine"],r["model"]]=[float(r[f]) for f in fields if r[f]]
    runs=defaultdict(list)
    for r in read(folder/"cohort-predictions.csv"): runs[r["scene"],r["source"],r["model"],int(r["round"])].append(r)
    detail=[]
    txt=["## Изменение числа операций и цены в модели с отложенной сценой", "",
         "Цена каждого фактора обучена только на другой куче. Сумма по четырём факторам даёт предсказанную "
         "разность K−B на этих же кадрах. Ошибка справа измерена на пяти сырых повторах. Остаток не использован "
         "для определения цен. Скалярная поправка оценивает добавочное время прохода по скалярной строке.", "",
         "| Сцена / лента / модель | От числа, мс | От цены, мс | Прогноз K−B, мс | Средняя абсолютная ошибка по кадрам, мс |",
         "|---|---:|---:|---:|---:|"]
    for k in sorted({key[:3] for key in runs}):
        records,values=decompose(norm,prices,k,runs)
        detail.extend(records)
        txt.append("| "+" | ".join(("/".join(k),*(f"{v:.4f}" for v in values[:3]),values[-1]))+" |")
    write_csv(folder/"cohort-delta.csv",("scene","source","model","factor","k_n_frame","b_n_frame","k_c_ns","b_c_ns",
              "number_ms","price_ms","predicted_delta_ms"),detail)
    (folder/"cohort-delta.md").write_text("\n".join(txt)+"\n")


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("tables",type=Path)
    calculate(parser.parse_args().tables)
