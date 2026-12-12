"""Баланс стоимости шагов с включёнными часами поиска: каждый измеренный интервал берётся один раз."""
from collections import defaultdict
from math import fsum

from box3d_atom_results import ENGINES, FRAMES, SUBSTEPS
from box3d_linux_atoms import spelling, write_csv


def budget_rows(p, run, counts, ns, routes):
    out = {}
    for name, keys in routes.items():
        out["search."+name] = (sum(ns[k] for k in keys)/1e6,sum(counts[k] for k in keys),"candidate_route")
    routes_ms=fsum(v[0] for v in out.values())
    loop_ms=ns["candidate_loop"]/1e6
    if loop_ms+1e-8<routes_ms: raise ValueError("inclusive loop is shorter than disjoint routes")
    out["search.loop_overhead"]=(loop_ms-routes_ms,counts["input_candidates"],"input_candidate")
    for name in ("warm","push","relax","velocities","motion"):
        unit="geometric_row_substep" if name in ("warm","push","relax") else "moving_body_substep"
        out[name]=(run.ms[name],run.count[name],unit)
    out["prepare"]=(run.ms["prepare"],run.count["prepare"],"positive_patch")
    if p=="ours":
        parts=run.meta["parts"]
        denom=parts*FRAMES if parts else None
        out["search.proxy_update"]=(ns["proxy_update"]/1e6,denom,"offered_shape_proxy")
        out["search.broad_update"]=(ns["broad_update"]/1e6,denom,"offered_shape_proxy")
        search_cost=loop_ms+out["search.proxy_update"][0]+out["search.broad_update"][0]
        out["search.outside_timed_regions"]=(run.ms["search"]-search_cost,None,None)
        out["publish.mixed"]=(run.ms["publish"],None,None)
    else:
        stock=run.meta["stock_ms"]
        out["search.stock_pairs"]=(stock["pairs"],None,None)
        out["search.outside_timed_regions"]=(stock["collide"]-loop_ms,None,None)
        out["publish.store"]=(stock["store"],run.count["prepare"],"positive_patch")
        out["publish.transforms"]=(stock["transforms"],run.count["motion"]//SUBSTEPS,"moving_body")
        out["publish.bounce"]=(stock["bounce"],None,None)
        out["publish.tree"]=(stock["tree"],None,None)
    out["step.unclocked"]=(run.residual,None,None)
    if min(v[0] for v in out.values()) < -1e-6 or abs(fsum(v[0] for v in out.values())-run.wall)>1e-6:
        raise ValueError(f"exclusive operation intervals fail to reconcile for {p}")
    return out


def measured(v):
    return v[1] is not None and v[1]>0


def shares(items, other, wall):
    pct=lambda t:100*t/wall
    priced = fsum(v[0] for v in items.values() if measured(v))
    common={k for k,v in items.items() if measured(v) and k in other and measured(other[k]) and v[2]==other[k][2]}
    separate=fsum(v[0] for k,v in items.items() if measured(v) and k not in ("prepare","relax"))
    shared=fsum(items[k][0] for k in common)
    common_separate=fsum(items[k][0] for k in common-{"prepare","relax"})
    search=fsum(v[0] for k,v in items.items() if k.startswith("search."))
    routes=fsum(v[0] for k,v in items.items() if k.startswith("search.") and
                k not in ("search.outside_timed_regions","search.stock_pairs"))
    return (pct(priced),pct(shared),pct(separate),pct(common_separate),100*routes/search,100*(1-items["step.unclocked"][0]/wall))


def match_rows(items, other):
    for k,a in items.items():
        if k not in other or not measured(a) or not measured(other[k]) or a[2]!=other[k][2]:
            continue
        b=other[k]
        ck,cb=a[0]/a[1],b[0]/b[1]
        number,price=(a[1]-b[1])*cb,a[1]*(ck-cb)
        if abs(number+price-(a[0]-b[0]))>1e-6:
            raise ValueError(f"signed budget does not close for {k}")
        yield (k,a[2],a[1]/FRAMES,b[1]/FRAMES,ck*1e6,cb*1e6,(a[0]-b[0])/FRAMES,number/FRAMES,price/FRAMES)


def budget_report(raw,out):
    by_run=defaultdict(dict)
    quantities,closures,pairs=[],[],[]
    for scene,source,r,p,wall,items in raw:
        by_run[scene,source,r][p]=(wall,items)
        for key,(ms,n,unit) in items.items():
            quantities.append((scene,source,r,p,key,ms/FRAMES,unit,n/FRAMES if n is not None else None,ms*1e6/n if n else None))
    grouped=defaultdict(list)
    for (scene,source,r),eng in by_run.items():
        pairs.extend((scene,source,r,*match) for match in match_rows(eng[ENGINES[0]][1],eng[ENGINES[1]][1]))
        for p,other in (ENGINES,ENGINES[::-1]):
            wall,items=eng[p]
            values=shares(items,eng[other][1],wall)
            closures.append((scene,source,r,p,*values))
            grouped[scene,source,p].append(values)
    key=("scene","source","round","engine")
    write_csv(out/"search-budget-operations.csv",(*key,"operation","ms_frame","unit","n_frame","ns_per_exposure"),quantities)
    write_csv(out/"search-budget-delta.csv",(*key[:3],"operation","unit","n_k","n_b","c_k_ns","c_b_ns","delta_ms",
              "number_ms","cost_ms"),pairs)
    write_csv(out/"search-budget-closure.csv",(*key,"priced_pct","paired_priced_pct","without_prepare_relax_pct",
              "paired_without_prepare_relax_pct","loop_proxies_over_search_pct","all_clocked_pct"),closures)
    return table(grouped,closures)+individual(by_run)


def individual(by_run):
    fields=(("ours","search.proxy_update"),("ours","search.broad_update"),("ours","search.loop_overhead"),
            ("box","search.stock_pairs"),("box","search.loop_overhead"),("box","publish.store"),("box","publish.transforms"))
    groups=defaultdict(list)
    for (scene,source,_),eng in by_run.items():
        groups[scene,source].append(tuple(eng[p][1][op][0]/FRAMES for p,op in fields))
    lines=["| Сцена / вход | K прокси | K широкий поиск | K управление циклом | B широкий поиск | B управление циклом | B запись импульсов | B завершение движений |",
           "|---|---:|---:|---:|---:|---:|---:|---:|"]
    for key,data in groups.items():
        lines.append("| "+" | ".join(("/".join(key),*(spelling(col) for col in zip(*data))))+" |")
    return ["Все времена в следующей таблице — миллисекунды на кадр, среднее пяти пусков [95 % ДИ].","",*lines,""]


def table(grouped,closures):
    lines=["### Непересекающиеся измеренные операции", "",
           "Из часов всего цикла кандидатов вычтена сумма его исходов. Полученный остаток включает "
           "переходы цикла и внутренние отметки времени, цена дана на входного кандидата. У K вне цикла измерены обновление "
           "всех прокси форм и широкий поиск по переданным прокси. У Box3D независимый stock pairs измеряет обновление "
           "широкой фазы, число затронутых прокси этот прибор не сообщает. Из stock collide вычтен только цикл кандидатов. "
           "Store и transforms у Box3D нормированы на положительные площадки и бодрствующие тела соответственно. "
           "Transforms включает завершение движения и CCD. Отскок, refit и необъяснённые остатки имеют отдельные строки.", "",
           "У общей доли обе программы используют один смысл события и положительный измеренный знаменатель. В полную "
           "операционную долю входят также односторонние единицы. Время и частота каждой процедуры образуют эффективную "
           "цену её входа. Отдельная выборка RIP определяет долю однозначных атомов в CPU-времени.", "",
           "| Сцена / вход / движок | Свой знаменатель, % | Общий знаменатель, % | Без prepare/relax, % | Общий без prepare/relax, % | Цикл и прокси / весь поиск, % |",
           "|---|---:|---:|---:|---:|---:|"]
    for key,data in grouped.items():
        cols=list(zip(*data))
        lines.append("| "+" | ".join(("/".join(key),*(spelling(v) for v in cols[:5])))+" |")
    hits=[sum(row[4+i]>=90 for row in closures) for i in range(4)]
    lines+=["",f"Порог 90 % в {len(closures)} прогонах по четырём долям таблицы достигнут соответственно "
            +", ".join(str(x) for x in hits)+" раз.", ""]
    return lines
