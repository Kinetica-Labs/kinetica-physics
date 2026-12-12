"""Held-out pile prediction using the actual common/one-sided manifold keys and executed packet lanes."""
import argparse
import csv
import itertools
import json
import math
from pathlib import Path
from statistics import mean, median

from box3d_atom_results import ENGINES, FRAMES, ROUNDS, SCENES, SUBSTEPS, trace
from box3d_linux_atoms import digest, spelling, write_csv
from box3d_linux_cross import table

FEATURES=("shared_key_rows","one_sided_key_rows","skipped_or_short_lanes","scalar_premium_rows")
PASSES=3*SUBSTEPS


def frames_of_keys(path):
    with path.open(newline="") as f:
        rows=csv.DictReader(f)
        row=next(rows,None)
        for frame in range(FRAMES):
            entries={}
            while row is not None and int(row["frame"])==frame:
                key=tuple(int(row[n]) for n in ("body_a","body_b","part_a","part_b"))
                count=int(row["rows"])
                if key in entries or key[0]>=key[1] or not 1<=count<=4: raise ValueError(f"{path}/{frame}: invalid live manifold")
                entries[key]=count
                row=next(rows,None)
            yield entries
        if row is not None: raise ValueError(f"{path}: unsorted frames or count overrun")


def verify(stem,ref):
    info=json.loads(stem.with_suffix(".json").read_text())["identity"]
    if (info["scene_sha256"].lower(),info["input_sha256"].lower())!=(ref["scene_sha"].lower(),ref["tape_sha"].lower()):
        raise ValueError(f"{stem}: scene or pose tape changed")
    if digest(stem.with_suffix(".readback")).lower()!=ref["readback_sha"].lower() or trace(stem.with_suffix(".log").read_text()).lower()!=ref["trace_sha"].lower():
        raise ValueError(f"{stem}: installed state or TRACE differs from batch")


def cohort(inputs,other,packet):
    shared=inputs.keys() & other.keys()
    both=sum(inputs[key] for key in shared)
    rows=sum(inputs.values())
    p={k:int(v) for k,v in packet.items()}
    if p["wide_rows"]+p["scalar_rows"]!=rows or p["wide_patches"]+p["scalar_patches"]-p["zero_point_patches"]!=len(inputs):
        raise ValueError("solver packet counts disagree with actual live positive keys")
    padding=8*p["vector_iterations"]-p["wide_rows"]
    if padding!=p["short_rows"]+p["dummy_rows"] or padding<0: raise ValueError("point-lane conservation failed")
    return (len(shared),len(inputs)-len(shared),both,rows-both,padding,p["scalar_rows"])


def load_counts(root,scene,src,receipts):
    key_stream,packets=[],[]
    for engine in ENGINES:
        ref=receipts[scene,src,1,engine]
        k=root/f"keys-{scene}-{src}-{engine}"
        p=root/f"packets-{scene}-{src}-{engine}"
        for stem in (k,p): verify(stem,ref)
        key_stream.append(frames_of_keys(k.with_suffix(".keys")))
        with p.with_suffix(".packets.csv").open(newline="") as f: packets.append(list(csv.DictReader(f)))
    if any(len(records)!=FRAMES for records in packets): raise ValueError("missing packet frames")
    result={engine:[] for engine in ENGINES}
    for i,(ka,ba) in enumerate(zip(*key_stream,strict=True)):
        for j,(engine,me,peer) in enumerate(zip(ENGINES,(ka,ba),(ba,ka))):
            if int(packets[j][i]["frame"])!=i: raise ValueError(f"missing packet frame: {i}")
            result[engine].append(cohort(me,peer,packets[j][i]))
    return result


def phase_times(path,prefix,counts):
    seen=set()
    sums=[0]*FRAMES
    selected={prefix+k for k in ("warm_start","push","relax")}
    with path.open(newline="") as f:
        for row in csv.DictReader(f):
            op=row["operation"]
            if op not in selected: continue
            frame=int(row["frame"])
            if not 0<=frame<FRAMES or (frame,op) in seen: raise ValueError(f"{path}: invalid frame/operation")
            if int(row["n"])!=SUBSTEPS*sum(counts[frame][2:4]): raise ValueError(f"{path}/{frame}: geometric row count changed")
            seen.add((frame,op))
            sums[frame]+=int(row["exclusive_ns"])
    if len(seen)!=len(selected)*FRAMES: raise ValueError(f"{path}: missing physical phase")
    return sums


def transform(row,model):
    ns=row[2:] if model=="cohorts_lanes_scalar" else (sum(row[2:4]),)
    return [value*PASSES for value in ns]


def linear(matrix,rhs):
    rows=[list(row)+[val] for row,val in zip(matrix,rhs)]
    for i in range(len(rows)):
        pivot=max(range(i,len(rows)),key=lambda j:abs(rows[j][i]))
        if abs(rows[pivot][i])<1e-11: return None
        rows[i],rows[pivot]=rows[pivot],rows[i]
        rows[i]=[x/rows[i][i] for x in rows[i]]
        for j in range(len(rows)):
            if j!=i: rows[j]=[a-rows[j][i]*b for a,b in zip(rows[j],rows[i])]
    return [row[-1] for row in rows]


def fit(rows,targets):
    d=len(rows[0])
    scales=[math.sqrt(math.fsum(r[j]**2 for r in rows)) or 1 for j in range(d)]
    x=[[v/scales[j] for j,v in enumerate(r)] for r in rows]
    dot=math.sumprod if hasattr(math,"sumprod") else lambda a,b:math.fsum(i*j for i,j in zip(a,b))
    cols=list(zip(*x))
    gram=[[dot(a,b) for b in cols] for a in cols]
    rhs=[dot(a,targets) for a in cols]
    best=math.inf; weights=[0.]*d
    for n in range(d+1):
        for subset in itertools.combinations(range(d),n):
            small=[[gram[j][k] for k in subset] for j in subset]
            solution=linear(small,[rhs[j] for j in subset])
            if solution is None or any(v<0 for v in solution): continue
            w=[0.]*d
            for i,v in zip(subset,solution): w[i]=v
            loss=math.fsum((dot(r,w)-y)**2 for r,y in zip(x,targets))
            if loss<best: best,weights=loss,w
    inverse=[linear(gram,[int(i==j) for j in range(d)]) for i in range(d)]
    condition=None if any(v is None for v in inverse) else max(sum(abs(x) for x in r) for r in gram)*max(sum(abs(x) for x in v) for v in inverse)
    return [v/s for v,s in zip(weights,scales)],condition


def learn(training,counts,times,engine,model):
    rows,targets=[],[]
    for src in ENGINES:
        scene=training,src,engine
        rows.extend(transform(v,model) for v in counts[scene])
        targets.extend(median(values) for values in zip(*(times[(*scene,r)] for r in ROUNDS)))
    return fit(rows,targets)


def summarize(values):
    absolute=sorted(abs(x) for x in values)
    return mean(values),mean(absolute),absolute[math.ceil(.99*len(absolute))-1],max(absolute)


def evaluate(held,train,model,counts,times,prices,errors,predictions):
    coefficients={}
    for engine in ENGINES:
        c,condition=learn(train,counts,times,engine,model)
        coefficients[engine]=c
        prices.append((held,train,engine,model,condition,*((c+[None]*4)[:4])))
    for src in ENGINES:
        predicted={p:[sum(a*b for a,b in zip(transform(v,model),coefficients[p]))/1e6 for v in counts[held,src,p]] for p in ENGINES}
        for r in ROUNDS:
            summary={p:[] for p in (*ENGINES,"K_minus_B")}
            for i in range(FRAMES):
                pk,pb=(predicted[p][i] for p in ENGINES)
                k,b=(times[held,src,p,r][i]/1e6 for p in ENGINES)
                summary["ours"].append(pk-k); summary["box"].append(pb-b)
                summary["K_minus_B"].append((pk-pb)-(k-b))
                predictions.append((held,src,r,i,model,k,b,pk,pb,summary["K_minus_B"][-1]))
            for engine,v in summary.items(): errors.append((held,src,r,engine,model,*summarize(v)))


def report(errors,out):
    lines=["## Перенос цены решателя на другую сцену", "",
           "Входные данные — все 600 кадров двух лент на каждой куче. Положительные площадки сопоставлены по двум "
           "идентификаторам тел и двум номерам частей. В общей площадке каждый движок сообщает собственное число "
           "своих геометрических строк. Пустые SIMD-полосы определены фактической максимальной длиной пакета. "
           "Цель прогноза — сумма непересекающихся часов warm, push и relax. В обучении используются покадровые "
           "медианы пяти измерений другой сцены. Проверка — все сырые кадры пяти прогонов отложенной сцены. "
           "Первая модель оценивает единую цену геометрической строки за проход, вторая — неотрицательную "
           "стоимость строк общей и односторонней площадок, пустой полосы и добавку за скаляр. Коэффициенты — "
           "оценки из общей длительности, отдельные контактные часы их не измеряли. В cohort-prices.csv приведено "
           "число обусловленности нормированной матрицы Грама по норме ∞. Отсутствующая оценка означает вырождение.", "",
           "| Сцена / лента / модель | Средняя абсолютная ошибка Δ, мс | p99 ошибки Δ, мс | Максимум ошибки Δ, мс |",
           "|---|---:|---:|---:|"]
    groups={}
    for scene,src,_,engine,model,*metrics in errors:
        if engine=="K_minus_B": groups.setdefault((scene,src,model),[]).append(metrics)
    for key,rows in sorted(groups.items()):
        cols=list(zip(*rows))
        lines.append("| "+" | ".join(("/".join(key),*(spelling(v) for v in cols[1:])))+" |")
    (out/"cohort.md").write_text("\n".join(lines)+"\n")


def run(root,batch,out):
    counts,times={},{}
    receipts=table(batch/"batch-integrity.csv")
    for scene in SCENES:
        for src in ENGINES:
            for p,series in load_counts(root,scene,src,receipts).items():
                counts[scene,src,p]=series
                for r in ROUNDS:
                    stem=root/f"batch-{r}-{scene}-{src}-{p}.batch.csv"
                    times[scene,src,p,r]=phase_times(stem,"k_" if p=="ours" else "b_",series)
    count_rows=((*key,i,*row) for key,series in counts.items() for i,row in enumerate(series))
    write_csv(out/"cohort-counts.csv",("scene","source","engine","frame","shared_manifolds","one_sided_manifolds",*FEATURES),count_rows)
    prices,errors,predictions=[],[],[]
    for held,train in zip(SCENES,reversed(SCENES)):
        for model in ("geometric_row","cohorts_lanes_scalar"):
            evaluate(held,train,model,counts,times,prices,errors,predictions)
    write_csv(out/"cohort-prices.csv",("held_scene","training_scene","engine","model","normalized_gram_condition_inf",
              "geometric_or_shared_ns","one_sided_ns","padding_ns","scalar_premium_ns"),prices)
    write_csv(out/"cohort-errors.csv",("scene","source","round","engine","model","bias_ms","mae_ms","p99_abs_ms","max_abs_ms"),errors)
    write_csv(out/"cohort-predictions.csv",("scene","source","round","frame","model","k_measured_ms","b_measured_ms",
              "k_predicted_ms","b_predicted_ms","delta_error_ms"),predictions)
    report(errors,out)


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    for name in ("raw","batch_tables","output"): parser.add_argument(name,type=Path)
    args=parser.parse_args()
    args.output.mkdir(parents=True,exist_ok=True)
    run(args.raw,args.batch_tables,args.output)
