"""Disjoint common-unit accounting. Every signal belongs to one row of one image of one replay."""
from collections import Counter, defaultdict

from box3d_atom_results import ENGINES
from box3d_linux_atoms import spelling, write_csv
from box3d_linux_pc_labels import ATOMS


def census(pc,geometry):
    counts={r["unit"]:float(r["n_frame"]) for r in pc.values() if r["unit"] and r["n_frame"]}
    counts.update({k:float(v["n_frame"]) for k,v in geometry.items()})
    counts["fresh"] = sum(counts[k] for k in ("fresh_empty","fresh_positive","sat_hit_empty",
                                              "sat_hit_positive","sat_full_empty","sat_full_positive"))
    return counts


def rank(lab,both,has_sweep):
    nonzero=lambda unit: all(d.get(unit,0)>0 for d in both)
    if lab in ("search.faces","search.edges","search.sat_combined") and both[0]["sat_faces"] and both[1]["sat_combined"]:
        return "atom","full_sat_request"
    if lab in ATOMS and nonzero(ATOMS[lab]):
        return "atom",ATOMS[lab]
    pairs={"warm.kernel":"patch_step","push.kernel":"patch_step","relax.kernel":"patch_step",
           "store.impulses":"patch","search.fresh_call":"fresh","search.hull_manifold":"hull_manifold",
           "search.sat_cache_support":"hull_manifold","geometry.rotate_hull":"hull_manifold","geometry.local_hull":"hull_manifold"}
    if lab in pairs and nonzero(pairs[lab]):
        return "procedure",pairs[lab]
    if lab=="ccd.sweep" and has_sweep:
        return "procedure","swept_body"
    return "open",""


def split(key,peers,searched,pc_cov,batched):
    k,b=(peers[(*key,p)] for p in ENGINES)
    counts=[census(records,searched[(*key,p)]) for p,records in zip(ENGINES,(k,b))]
    sweep=None
    if batched:
        sweep=[float(batched[(*key,"ours")]["k_finish_motion"]["aux"]),float(batched[(*key,"box")]["b_solve_continuous"]["n"])]
    output,groups=[],[]
    for p,rows in zip(ENGINES,(k,b)):
        hist,unknown=Counter(),Counter()
        for lab,row in rows.items():
            grade,unit=rank(lab,counts,sweep is not None and min(sweep)>0)
            samples=int(row["samples"])
            hist[grade]+=samples
            if grade=="open": unknown[lab]+=samples
            output.append((*key,p,lab,grade,unit,samples))
        check=pc_cov[(*key,p)]
        signals=int(check["samples"])
        if hist.total()!=signals: raise ValueError(f"{key}/{p}: PC attribution lost samples")
        bound=signals+int(check["overruns"])
        if hist["atom"]<int(check["paired_atomic"]): raise ValueError(f"{key}/{p}: lost a common atom")
        pick=unknown.most_common(1)[0] if unknown else ("",0)
        groups.append((*key,p,signals,bound,100*hist["atom"]/bound,100*(hist["atom"]+hist["procedure"])/bound,
                       pick[0],100*pick[1]/signals))
    return output,groups


def calculate(pc,search,coverage,batch=None):
    detail,groups=[],[]
    for key in sorted({k[:3] for k in pc}):
        pieces,summary=split(key,pc,search,coverage,batch)
        detail.extend(pieces)
        groups.extend(summary)
    return detail,groups


def report(pc,search,coverage,batch,out):
    detail,groups=calculate(pc,search,coverage,batch)
    k=("scene","source","round","engine")
    write_csv(out/"pc-common-operations.csv",(*k,"operation","grade","common_unit","samples"),detail)
    write_csv(out/"pc-common-coverage.csv",(*k,"samples","samples_plus_overruns","common_atomic_pct",
              "common_including_procedures_pct","largest_open","largest_open_pct"),groups)
    unique=defaultdict(list)
    for s,q,r,p,*cols in groups: unique[s,q,p].append(cols)
    lines=["## Общие натуральные единицы и предел детализации", "",
           "Все проценты получены исключительно из попаданий PC внутри шага. В знаменателе остаются внешние "
           "модули и все потери таймера. Полный SAT-запрос объединяет результаты граней и рёбер K в одну "
           "непересекающуюся группу, сопоставимую с одним запросом AtWidth у B. Единицы физических операций "
           "взяты из независимых целочисленных счётчиков на том же установленном состоянии. В дополнительной "
           "колонке общие инструкции проходов, свежих геометрических запросов, хранения импульсов и (при проверенном "
           "счётчике обоих движков) непрерывного обзора быстрого тела оплачиваются на вызов целой процедуры. "
           "Эта часть не выделяет нормаль или трение. Времена разных бинарных образов и вложенных этапов не складываются.", "",
           "| Сцена / лента / движок | Общие атомы, % | Включая общие процедуры, % | Крупнейший остаток | % всех PC |",
           "|---|---:|---:|---|---:|"]
    for key,series in sorted(unique.items()):
        cols=list(zip(*series)); names=Counter(cols[4])
        labels=", ".join(f"{n} ({c}/5)" for n,c in names.most_common())
        lines.append("| "+" | ".join(("/".join(key),spelling(cols[2]),spelling(cols[3]),labels,spelling(cols[5])))+" |")
    passed=lambda col: sum(row[col]>=90 for row in groups)
    lines += ["",f"Порог 90% достигнут для общих атомов в {passed(6)}/{len(groups)} запусках, "
              f"при добавлении смешанных процедур — в {passed(7)}/{len(groups)}.", ""]
    (out/"pc-common.md").write_text("\n".join(lines)+"\n")
