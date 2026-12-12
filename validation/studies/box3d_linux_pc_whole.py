"""Покрытие всего потока шагов выборкой RIP, счётчики работы из сверенных повторов тех же 600 состояний."""
import csv
import json
from collections import Counter, defaultdict

from box3d_atom_results import BODY_COUNT, ENGINES, FRAMES, SUBSTEPS, trace
from box3d_linux_atoms import digest, receipt, spelling, write_csv
from box3d_linux_pc_labels import ATOMS, INDEXED, classify
import box3d_linux_pc_sat as sat
from box3d_linux_packets import summarize


def search_census(out, verified):
    result = defaultdict(dict)
    if verified:
        with (out/"search-detail.csv").open(newline="") as f:
            for row in csv.DictReader(f):
                key = row["scene"],row["source"],int(row["round"]),row["engine"]
                total = float(row["n_frame"])*FRAMES
                if abs(total-round(total))>1e-6:
                    raise ValueError("noninteger recovered search exposure")
                result[key][row["operation"]] = round(total)
    return result


def packet_census(root, scans):
    if not (root/"packets.done").is_file():
        return defaultdict(dict)
    images = json.loads((root/"packets.done").read_text())
    result = {}
    for (scene,source),engines in scans.items():
        for p,sampled in engines.items():
            base = sampled[0][2]
            stem = root/f"packets-{scene}-{source}-{p}"
            receipt(stem,scene,p,images,base.meta["pose_sha"])
            if digest(stem.with_suffix(".readback"))!=base.meta["readback_sha"] or trace(stem.with_suffix(".log").read_text())!=base.meta["trace_sha"]:
                raise ValueError(f"{stem}: packet counters changed trace or restored wire input")
            control = (root/f"1-{scene}-{source}-{p}").with_suffix(".packing" if p=="ours" else ".stages")
            n = summarize(stem.with_suffix(".packets.csv"),control,p)["counts"]
            result[scene,source,p]=dict(lane_row_step=SUBSTEPS*(8*n["vector_iterations"]+n["scalar_rows"]),
                                        lane_patch_step=SUBSTEPS*(8*n["packets"]+n["scalar_patches"]),
                                        packet_body_access=SUBSTEPS*2*n["packets"])
    return result


def exposures(run, engine, search, packet):
    out = dict(patch_step=run.count["prepare"]*SUBSTEPS,patch=run.count["prepare"],body_step=run.count["motion"],**packet)
    if engine=="ours":
        out["body_frame"] = BODY_COUNT*FRAMES
    if search:
        out.update({k:search[k] for k in ("sat_faces","sat_edges","sat_combined","face_clip","plane_test","hull_manifold")})
        out["gjk_narrow"] = search["gjk_far"]+search["gjk_near"] if engine=="ours" else search["gjk_distance"]
        out["fresh"] = sum(search[k] for k in ("fresh_empty","fresh_positive","sat_hit_empty","sat_hit_positive",
                                                "sat_full_empty","sat_full_positive"))
        # В ShapePairs::examine одна проверка до сертификата. В examineWithin та же проверка для каждого свежего входа.
        if engine=="ours":
            out["sphere_test"] = search["sphere_reject"]+search["far_certificate"]+2*out["fresh"]
            if out["sat_faces"]!=out["hull_manifold"] or out["sat_edges"]>out["sat_faces"]:
                raise ValueError("sharp hull tape took a second SAT path without a counter")
            out["transformed_hull"]=out["hull_manifold"]
    return out


def attributed(s, engine, maps, symbol_table):
    hist = Counter()
    for phase,counts in enumerate(s["phases"]):
        for site,count in counts.items():
            key = engine,phase,site
            if key not in symbol_table:
                operation = classify(maps.get(site,()),engine,phase) if isinstance(site,int) else "residual.external"
                symbol_table[key] = [operation,0]
            symbol_table[key][1] += count
            hist[symbol_table[key][0]] += count
    if hist.total()!=s["meta"]["samples_in_step"]:
        raise ValueError("whole-step sample classifier lost events")
    return hist


def unit_name(name):
    return ATOMS.get(name,INDEXED.get(name))


def measured(k, b, unit):
    return unit is not None and min(k.get(unit,0),b.get(unit,0))>0


def account(s, hist, nk, nb, run_id):
    total = hist.total()
    weight = s["cpu_ns"]/total
    matched = lambda name: measured(nk,nb,unit_name(name))
    named = sum(n for lab,n in hist.items() if not lab.startswith("residual."))
    indexed = sum(n for lab,n in hist.items() if nk.get(unit_name(lab),0)>0)
    strict = sum(n for lab,n in hist.items() if lab in ATOMS and nk.get(ATOMS[lab],0)>0)
    common = sum(n for lab,n in hist.items() if lab in ATOMS and matched(lab))
    lost = s["meta"]["timer_overruns"]
    rows = []
    for lab,n in sorted(hist.items()):
        unit = unit_name(lab)
        dep = nk.get(unit,0)
        grade = ("atom" if lab in ATOMS else "indexed") if dep else ("residual" if lab.startswith("residual.") else "named")
        rows.append((*run_id,lab,grade,unit,dep/FRAMES if dep else None,n,100*n/total,
                     weight*n/FRAMES/1e6,weight*n/dep if dep else None))
    if not 0<=common<=strict<=indexed<=named<=total:
        raise ValueError("invalid whole-step coverage hierarchy")
    return rows,(*run_id,total,named,indexed,strict,common,lost,weight,
                 *(100*n/total for n in (named,indexed,strict,common)),100*common/(total+lost))


def delta(hist, weights, dens, lab):
    unit = unit_name(lab)
    nk,nb=(c.get(unit,0) for c in dens)
    tk,tb=(h[lab]*w for h,w in zip(hist,weights))
    ck,cb=(tk/nk if nk else None),(tb/nb if nb else None)
    work=(nk-nb)*cb if nk and nb else None
    price=nk*(ck-cb) if nk and nb else None
    if work is not None and abs((tk-tb)-(work+price))>1e-4:
        raise ValueError("unbalanced CPU contribution")
    frame = lambda n: n/(FRAMES*1e6) if n is not None else None
    return (lab,unit,nk/FRAMES if nk else None,nb/FRAMES if nb else None,ck,cb,frame(tk),frame(tb),
            frame(tk-tb),frame(work),frame(price))


def paired_rows(key, engines, census, packets, maps, symbols, tables):
    scene,source = key
    for i,(left,right) in enumerate(zip(*(engines[p] for p in ENGINES),strict=True),1):
        sketches,weights,dens=[],[],[]
        for p,(sample,run,_) in zip(ENGINES,(left,right)):
            sketches.append(attributed(sample,p,maps[p],symbols))
            weights.append(sample["cpu_ns"]/sketches[-1].total())
            dens.append(exposures(run,p,census[scene,source,i,p],packets[scene,source,p]))
        for j,(p,triple) in enumerate(zip(ENGINES,(left,right))):
            rows,coverage=account(triple[0],sketches[j],dens[j],dens[1-j],(scene,source,i,p))
            tables["units"].extend(rows)
            tables["coverage"].append(coverage)
        for lab in sorted(set(sketches[0])|set(sketches[1])):
            tables["delta"].append((scene,source,i,*delta(sketches,weights,dens,lab)))
        tables["sat"].extend(sat.rows(scene,source,i,sketches,weights,dens))


def coverage_report(rows):
    grouped = defaultdict(list)
    for scene,source,_,p,*data in rows:
        grouped[scene,source,p].append(data)
    lines = ["## Все отсчёты счётчика команд внутри шага", "",
             "Знаменатель — все сигналы в интервале шага, в том числе libc и неразрешённые адреса. Самый глубокий "
             "подтверждённый участок фактической inline-цепочки получает один отсчёт. Общие листовые GJK и обход дерева "
             "учтены как именованные с неопределённым вызывающим контекстом. Распределение использует CPU-время "
             "только того же профилированного процесса. При наличии packets число реально исполненных строковых полос за "
             "подшаг равно 8 × числу SIMD-итераций + скалярные строки. Для площадок используется 8 × число пакетов + "
             "скалярные площадки, включая нулевые и заполнители. Пересчёт сверяется с геометрическими строками plain "
             "по каждому кадру и с SHA TRACE и установленного состояния. Счётчики "
             "узкой фазы доступны при совпадении входа, TRACE, readback и контактных счётчиков запуска search-count.", "",
             "| Сцена / источник / движок | Всего сигналов | Узнана операция, % | Есть счётчик, % | Однородный атом, % "
             "| Есть общий знаменатель K и B, % | При всех потерях таймера в остатке, % |",
             "|---|---:|---:|---:|---:|---:|---:|"]
    for key,data in grouped.items():
        cols=list(zip(*data))
        lines.append("| "+" | ".join(("/".join(key),*(spelling(cols[k]) for k in (0,7,8,9,10,11))))+" |")
    n=len(rows)
    hits=sum(row[-1]>=90 for row in rows)
    lines += ["", f"Строгая доля на общей единице при полной потере нераспределённых сигналов достигла 90 % в {hits}/{n} прогонах.",
              "Для всей процедуры warm/push/relax эффективная единица — площадка за подшаг. Однородные операции выделены "
              "только внутри подтверждённых циклов по строкам или площадкам. Число успешных переносов не задаёт число "
              "попыток переноса. Число разрешённых площадок не задаёт количество обращений к раскраске либо CCD. "
              "Известный адрес без сопоставимого счётчика сохраняет своё CPU-время в таблице.", ""]
    lines += ["Загрузка и запись скоростей отнесены к warm, push или relax только при наличии исходной строки "
              "W8 и родительского прохода в inline-цепочке. На обеих сторонах один пакет вызывает две загрузки и "
              "две записи по индексам тел, включая сторону с пропущенной статической записью. Единица здесь — "
              "вызов для восьми полос. В Box3D собственное время SAT W8 входит в число запросов AtWidth. "
              "В convex-сценах ClipPolygon и FindIncidentFace принадлежат отсечению одной площадки; число отсечений "
              "полигона отдельной плоскостью в этот знаменатель не входит.", ""]
    return lines


def whole_report(root,scans,maps,out,verified_search):
    census=search_census(out,verified_search)
    packets=packet_census(root,scans)
    symbols,tables={},{k:[] for k in ("coverage","units","delta","sat")}
    for key,engines in scans.items():
        paired_rows(key,engines,census,packets,maps,symbols,tables)
    index=("scene","source","round")
    receipts=((*key,r,p,x[1].meta["pose_sha"],x[1].meta["readback_sha"],x[1].meta["trace_sha"])
              for key,eng in scans.items() for p,runs in eng.items() for r,x in enumerate(runs,1))
    write_csv(out/"pc-identity.csv",(*index,"engine","tape_sha","readback_sha","trace_sha"),receipts)
    write_csv(out/"pc-whole-coverage.csv",(*index,"engine","samples","named","denominated","atomic","paired_atomic",
              "overruns","weight_ns","named_pct","denominated_pct","atomic_pct","paired_atomic_pct","paired_worst_overrun_pct"),tables["coverage"])
    write_csv(out/"pc-whole-units.csv",(*index,"engine","operation","grade","unit","n_frame","samples","sample_pct",
              "cpu_ms_frame","exclusive_cpu_ns_per_unit"),tables["units"])
    write_csv(out/"pc-whole-delta.csv",(*index,"operation","unit","k_n_frame","b_n_frame","k_c_ns","b_c_ns",
              "k_exclusive_cpu_ms","b_exclusive_cpu_ms","delta_cpu_ms","number_cpu_ms","cost_cpu_ms"),tables["delta"])
    address_rows=((p,phase,hex(site) if isinstance(site,int) else site[1],op,n,
                   json.dumps(maps[p].get(site,()),ensure_ascii=False)) for (p,phase,site),(op,n) in symbols.items())
    write_csv(out/"pc-whole-symbols.csv",("engine","relax","exe_offset_or_external_module","operation","hits","inline_chain"),address_rows)
    return coverage_report(tables["coverage"])+sat.report(tables["sat"],out)
