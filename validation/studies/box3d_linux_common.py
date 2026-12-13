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


def rank(lab,both,engine,batch_n):
    nonzero=lambda unit: all(d.get(unit,0)>0 for d in both)
    if lab in ("search.faces","search.edges","search.sat_combined") and both[0]["sat_faces"] and both[1]["sat_combined"]:
        return "atom","full_sat_request"
    if lab in ATOMS and nonzero(ATOMS[lab]):
        return "atom",ATOMS[lab]
    pairs={"warm.kernel":"patch_step","push.kernel":"patch_step","relax.kernel":"patch_step",
           "store.impulses":"patch","search.fresh_call":"fresh","search.hull_manifold":"hull_manifold",
           "search.sat_cache_support":"hull_manifold","geometry.rotate_hull":"hull_manifold","geometry.local_hull":"hull_manifold",
           "prepare.contacts":"patch","prepare.pack":"patch","search.gjk_discrete_only":"fresh"}
    # physics_world.c:584–796 consumes the contact interval. ShapePairSearch::collect also updates every proxy before its loop.
    if engine=="box" and lab=="search.candidate_dispatch": pairs[lab]="input_candidates"
    if lab in pairs and nonzero(pairs[lab]):
        return "procedure",pairs[lab]
    for operation,unit in (("ccd.sweep","swept_body"),("ccd.gjk_only","swept_body"),
                           ("store.restitution","offered_bounce_row"),("store.body","finalized_body")):
        if lab==operation and batch_n.get(unit,False): return "procedure",unit
    return "open",""


def split(key,peers,searched,pc_cov,batched):
    k,b=(peers[(*key,p)] for p in ENGINES)
    counts=[census(records,searched[(*key,p)]) for p,records in zip(ENGINES,(k,b))]
    batch_n={}
    if batched:
        for unit,kname,col,bname in (("swept_body","k_finish_motion","aux","b_solve_continuous"),
                                    ("offered_bounce_row","k_restitution","n","b_restitution"),
                                    ("finalized_body","k_publish_bodies","n","b_finalize_bodies")):
            batch_n[unit]=min(float(batched[(*key,"ours")][kname][col]),float(batched[(*key,"box")][bname]["n"]))>0
    output,groups=[],[]
    for p,rows in zip(ENGINES,(k,b)):
        hist,unknown=Counter(),Counter()
        for lab,row in rows.items():
            grade,unit=rank(lab,counts,p,batch_n)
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
        # The sampler did not record callers for these addresses. A successful-recycle counter cannot count failed probes.
        unresolved=("residual.exe","residual.external","tree.unplaced","search.gjk_unplaced","geometry.hull_support","search.recycle_probe")
        lacking=sum(unknown[n] for n in unresolved)
        groups.append((*key,p,signals,bound,100*hist["atom"]/bound,100*(hist["atom"]+hist["procedure"])/bound,
                       pick[0],100*pick[1]/signals,100*lacking/signals,100*(bound-lacking)/bound))
    return output,groups


def calculate(pc,search,coverage,batch=None):
    detail,groups=[],[]
    for key in sorted({k[:3] for k in pc}):
        pieces,summary=split(key,pc,search,coverage,batch)
        detail.extend(pieces)
        groups.extend(summary)
    return detail,groups


def assign_gjk(pc,pc_path,raw,out):
    import box3d_linux_pc_gjk as gjk
    sites=gjk.locations(pc_path/"pc-whole-symbols.csv")
    result=[]
    for key,rows in pc.items():
        hits=gjk.attribution(raw,key,sites,rows)
        if not hits["no_caller"] and "search.gjk_unplaced" in rows:
            item=rows["search.gjk_unplaced"]
            for name,part in (("search.gjk_discrete_only","only_discrete"),("ccd.gjk_only","only_ccd")):
                if hits[part]: rows[name]=dict(item,samples=hits[part])
            rows["search.gjk_unplaced"]=dict(item,samples=hits["both"])
        result.append((*key,*(hits[k] for k in ("only_discrete","only_ccd","both","no_caller"))))
    write_csv(out/"pc-gjk-callers.csv",("scene","source","round","engine","discrete_only","ccd_only","ambiguous","no_caller"),result)


def report(pc,search,coverage,batch,out):
    detail,groups=calculate(pc,search,coverage,batch)
    k=("scene","source","round","engine")
    write_csv(out/"pc-common-operations.csv",(*k,"operation","grade","common_unit","samples"),detail)
    write_csv(out/"pc-common-coverage.csv",(*k,"samples","samples_plus_overruns","common_atomic_pct",
              "common_including_procedures_pct","largest_open","largest_open_pct","without_caller_or_attempt_count_pct",
              "ceiling_if_all_other_samples_resolved_pct"),groups)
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
           "Последняя колонка — потолок доступного свидетельства, если все прочие адреса и все пропущенные "
           "сигналы удалось бы разметить. Исключены внешние/неразрешённые адреса, дерево и GJK с неопределённым "
           "вызывающим контекстом, общий support и попытки переноса без счётчика отказов.", "",
           "| Сцена / лента / движок | Общие атомы, % | Включая общие процедуры, % | Крупнейший остаток | % всех PC | Условный потолок, % |",
           "|---|---:|---:|---|---:|---:|"]
    for key,series in sorted(unique.items()):
        cols=list(zip(*series)); names=Counter(cols[4])
        labels=", ".join(f"{n} ({c}/5)" for n,c in names.most_common())
        lines.append("| "+" | ".join(("/".join(key),spelling(cols[2]),spelling(cols[3]),labels,spelling(cols[5]),spelling(cols[7])))+" |")
    passed=lambda col: sum(row[col]>=90 for row in groups)
    lines += ["",f"Порог 90% достигнут для общих атомов в {passed(6)}/{len(groups)} запусках, "
              f"при добавлении смешанных процедур — в {passed(7)}/{len(groups)}.", ""]
    (out/"pc-common.md").write_text("\n".join(lines)+"\n")
