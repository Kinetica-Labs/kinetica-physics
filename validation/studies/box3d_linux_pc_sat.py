"""Цена указанных инструкций поиска оси при двух одинаково определённых единицах работы."""
from box3d_atom_results import FRAMES
from box3d_linux_atoms import spelling, write_csv


def rows(scene,source,circle,hist,weights,exposure):
    # Ядра K идут между двумя счетчиками внутри одного finitePatch. Остаток процедуры здесь не распределяем.
    nk_face=exposure[0].get("sat_faces",0)
    if not nk_face or not exposure[1].get("sat_combined",0):
        return []
    k=hist[0]["search.faces"]+hist[0]["search.edges"]
    b=hist[1]["search.sat_combined"]
    ns=[k*weights[0],b*weights[1]]
    out=[]
    for name in ("full_sat_request","fresh_hull_request"):
        nk,nb=nk_face,exposure[1]["sat_combined"]
        if name=="fresh_hull_request":
            nk,nb=[d["hull_manifold"] for d in exposure]
            ns[1]+=hist[1]["search.sat_cache_support"]*weights[1]
        ck,cb=ns[0]/nk,ns[1]/nb
        amount=(nk-nb)*cb
        price=nk*(ck-cb)
        if abs(sum((amount,price))-(ns[0]-ns[1]))>1e-4:
            raise ValueError("SAT PC contributions do not close")
        out.append((scene,source,circle,name,nk/FRAMES,nb/FRAMES,ck,cb,
                    *((x/1e6/FRAMES) for x in (*ns,amount,price,amount+price))))
    return out


def report(data,out):
    write_csv(out/"pc-search-axis.csv",("scene","source","round","unit","k_n_frame","b_n_frame","k_ns","b_ns",
              "k_cpu_ms","b_cpu_ms","number_ms","cost_ms","delta_ms"),data)
    lines=["### Поиск разделяющей оси на записи поз", "",
           "Обе сцены состоят из 769 выпуклых частей без скругления. Наблюдаемое число входов K в incidentPatch "
           "совпало с числом вызовов referenceFace; ветвь рельефа дала ноль входов. В finitePatch запрос всегда "
           "проверяет грани A и B, а рёбра — при недостаточной границе после отсечения. Сборка площадки и пересечение "
           "полигона остаются вне этого времени. В Box3D полный запрос — один вызов ComputeSeparatingAxisAtWidth. "
           "Дополнительная строка по одному свежему hull-запросу включает собственный код FindHullSupportVertex "
           "на кэшированной оси. Время — сумма RIP внутри установленных процедур. Неатрибутируемые внешние "
           "инструкции сохраняются в остатке; это не полная цена геометрии.", "",
           "| Сцена / лента / запрос | n K/B за кадр | K, нс | B, нс | От числа, мс | От цены, мс | K−B, мс |",
           "|---|---:|---:|---:|---:|---:|---:|"]
    by={}
    for scene,source,_,key,*d in data:
        by.setdefault((scene,source,key),[]).append(d)
    for key,reps in by.items():
        n,m,*values=zip(*reps)
        if len(set(n))!=1 or len(set(m))!=1: raise ValueError("SAT count drift between rounds")
        lines.append("| "+ " | ".join(("/".join(key),f"{n[0]:.2f} / {m[0]:.2f}",*(spelling(values[i]) for i in (0,1,4,5,6))))+" |")
    return lines+[""]
