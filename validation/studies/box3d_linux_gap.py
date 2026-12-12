"""Предсказание разрыва в отложенном парном прогоне по единичным ценам четырёх остальных пар."""
import argparse
import csv
from collections import defaultdict
from pathlib import Path
from statistics import mean

from box3d_atom_results import GROUPS, ROUNDS
from box3d_linux_atoms import DENOMINATED, spelling, write_csv


GROUP_SETS = {"all": tuple(GROUPS), "per_unit": DENOMINATED, "four": ("warm","push","velocities","motion")}


def read_tables(tables):
    atoms, wall = defaultdict(dict), defaultdict(dict)
    for name, data, column in (("stage-atoms",atoms,"group"),("stage-closure",wall,"engine")):
        with (tables/(name+".csv")).open(newline="") as f:
            for row in csv.DictReader(f):
                at = row["scene"], row["source"], int(row["round"])
                key = row[column]
                if key in data[at]:
                    raise ValueError(f"duplicate {name} data for {at}/{key}")
                data[at][key] = row
    if set(atoms)!=set(wall):
        raise ValueError("unpaired stage or clock table")
    return atoms,wall


def mean_cost(other, group, engine):
    time = sum(float(pair[group][engine+"_ms"]) for pair in other)
    count = sum(float(pair[group]["n_"+engine]) for pair in other)
    if count<=0:
        raise ValueError(f"cannot train a positive unit price for {group}/{engine}")
    return time/count  # мс/единицу; и время, и число операций приведены к одному кадру


def heldout(other, test, wall, groups):
    number = cost = 0.0
    seen = {"k":0.0,"b":0.0}
    clock = {e:float(wall[name]["step_ms"]) for e,name in (("k","ours"),("b","box"))}
    for group in groups:
        current = test[group]
        nk,nb = float(current["n_k"]),float(current["n_b"])
        ck,cb = (mean_cost(other,group,e) for e in ("k","b"))
        number += (nk-nb)*cb
        cost += nk*(ck-cb)
        for e in seen:
            seen[e] += float(current[e+"_ms"])
    delta = clock["k"]-clock["b"]
    estimate = number+cost
    observed = seen["k"]-seen["b"]
    return (delta,number,cost,estimate,delta-estimate,abs(delta-estimate),observed,delta-observed,
            100*seen["k"]/clock["k"],100*seen["b"]/clock["b"])


def observed_range(series):
    return f"{mean(series):.4g} ({min(series):.4g}…{max(series):.4g})"


def report(tables):
    atoms, wall = read_tables(tables)
    lines = ["## Проверка цен на отложенной паре", "",
             "Для каждого из пяти кругов единичную цену оценили по суммам времени и числа операций остальных четырёх. "
             "Умножение использует счётчики отложенного круга. Эталон этого круга — разность внешних таймеров шагов. "
             "Сумма восьми стадий включает поиск и завершение с единицей «кадр». Шесть стадий включают смешанные "
             "подготовку и релаксацию. Последние четыре — warm, push, интеграция скоростей и движения. Warm объединяет "
             "несколько импульсов. В квадратных скобках 95 % интервал пяти измеренных пар. Для взаимозависимых прогнозов "
             "и их ошибок показано среднее (минимум…максимум). Последняя колонка считает круги, где доли времени "
             "исследованных групп ≥90 % у обоих.", "",
             "| Сцена / источник / группы | Внешний K−B, мс | Прогноз K−B, мс | Средняя абсолютная ошибка, мс | Покрытие K, % | Покрытие B, % | Оба ≥90 % |",
             "|---|---:|---:|---:|---:|---:|---:|"]
    rows = []
    for scene,source in sorted({key[:2] for key in atoms}):
        for name,groups in GROUP_SETS.items():
            values = []
            for r in ROUNDS:
                other = [atoms[scene,source,i] for i in ROUNDS if i!=r]
                data = heldout(other,atoms[scene,source,r],wall[scene,source,r],groups)
                rows.append((scene,source,r,name,*data))
                values.append(data)
            cols = list(zip(*values))
            passed = sum(min(a,b)>=90 for a,b in zip(cols[-2],cols[-1]))
            line = ["/".join((scene,source,name)),spelling(cols[0]),observed_range(cols[3]),observed_range(cols[5]),
                    spelling(cols[8]),spelling(cols[9]),f"{passed}/5"]
            lines.append("| "+" | ".join(line)+" |")
    write_csv(tables/"stage-heldout.csv",("scene","source","round","groups","external_delta_ms","predicted_number_ms",
              "predicted_cost_ms","predicted_delta_ms","signed_error_ms","absolute_error_ms","observed_stage_delta_ms",
              "unassigned_delta_ms","observed_k_pct","observed_b_pct"),rows)
    return [*lines,"", "Относительная ошибка разрыва теряет смысл при близкой к нулю разности внешних часов. "
            "Взаимная компенсация неразмеченного времени двух движков возможна даже при малой ошибке предсказания.",
            ""]


if __name__=="__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("tables",type=Path)
    args = parser.parse_args()
    print("\n".join(report(args.tables)))
