"""Сверка трёх независимых приборов. Время разных образов не складывается."""
import argparse
import csv
from collections import defaultdict
from pathlib import Path
from statistics import mean

from box3d_atom_results import ENGINES, FRAMES, ROUNDS, SCENES
from box3d_linux_atoms import write_csv
import box3d_linux_common as common


def table(path,tag=None):
    rows={}
    with path.open(newline="") as f:
        for row in csv.DictReader(f):
            key=row["scene"],row["source"],int(row["round"])
            if "engine" in row: key=(*key,row["engine"])
            if tag: key=(*key,row[tag])
            if key in rows: raise ValueError(f"{path}: duplicate key {key}")
            rows[key]=row
    return rows


def common_states(pc,batch):
    expected={(s,q,r,p) for s in SCENES for q in ENGINES for r in ROUNDS for p in ENGINES}
    if set(pc)!=expected or set(batch)!=expected: raise ValueError("expected all 40 repeats")
    for key in sorted(expected):
        if any(pc[key][f].lower()!=batch[key][f].lower() for f in ("tape_sha","trace_sha","readback_sha")):
            raise ValueError(f"{key}: trace, input or installed wire state differs")
        yield key


def equal_count(a,b,key):
    if abs(float(a)-float(b))*FRAMES>1e-4: raise ValueError(f"{key}: observed operation counts differ: {a} vs {b}")


CANDIDATE={"search.fresh_call","search.faces","search.edges","search.sat_combined","search.sat_cache_support",
           "search.clip","search.hull_manifold","search.sphere_test","search.plane","search.gjk_narrow",
           "search.recycle_probe","geometry.rotate_hull","geometry.local_hull"}


def marked(rows,operation):
    """Возвращает время только файлов/функций на определённой границе. Пропуски классификатора остаются пропусками."""
    names={"candidate_loop":CANDIDATE,"proxy_update":{"search.proxy"},"broad_update":{"search.broad"},
           "integrate_velocity":{"motion.velocity"},"integrate_position":{"motion.position"}}
    if operation in names:
        accepted=names[operation]
    else:
        phase="warm" if operation=="warm_start" else operation
        accepted={n for n in rows if n.startswith(phase+".")} | {"driver."+phase}
    return sum(float(row["cpu_ms_frame"]) for lab,row in rows.items() if lab in accepted)


def phase_rows(key,search,batch,pc,stages):
    side=key[-1]
    prefix="k_" if side=="ours" else "b_"
    col="n_k" if side=="ours" else "n_b"
    for phase,stage in (("integrate_velocity","velocities"),("warm_start","warm"),("push","push"),
                        ("integrate_position","motion"),("relax","relax")):
        op=batch[prefix+phase]
        n=float(op["n"])
        equal_count(n,stages[(*key[:3],stage)][col],(*key,phase))
        lanes={float(row["n_frame"]) for row in pc.values() if row["unit"]=="lane_row_step" and row["n_frame"]}
        if len(lanes)!=1: raise ValueError(f"{key}: inconsistent packet census")
        ratio=next(iter(lanes))/n if phase in ("warm_start","push","relax") else None
        yield (*key,phase,op["unit"],n,ratio,op["exclusive_ms"],marked(pc,phase),None)
    candidate="k_candidate_loop" if side=="ours" else "b_collide_task"
    op=batch[candidate]
    equal_count(op["n"],search["input_candidates"]["n_frame"],(*key,candidate))
    yield (*key,"candidate_loop",op["unit"],op["n"],None,op["inclusive_ms"],marked(pc,"candidate_loop"),
           search["candidate_loop"]["ms_frame"])
    if side=="ours":
        for phase,id in (("proxy_update","k_update_shapes"),("broad_update","k_update_candidates")):
            op=batch[id]
            yield (*key,phase,op["unit"],op["n"],None,op["inclusive_ms"],marked(pc,phase),search[phase]["ms_frame"])


def group(rows):
    out=defaultdict(dict)
    for key,val in rows.items(): out[key[:-1]][key[-1]]=val
    return out


def cross(pc_path,batch_path,out,raw=None):
    stages=table(pc_path/"stage-atoms.csv","group")
    counts=table(pc_path/"pc-counts.csv")
    timing=table(batch_path/"batch-closure.csv")
    pc=group(table(pc_path/"pc-whole-units.csv","operation"))
    search=group(table(pc_path/"search-detail.csv","operation"))
    batch=group(table(batch_path/"batch-operations.csv","operation"))
    result,controls=[],[]
    for key in common_states(table(pc_path/"pc-identity.csv"),table(batch_path/"batch-integrity.csv")):
        result.extend(phase_rows(key,search[key],batch[key],pc[key],stages))
        a,b=counts[key],timing[key]
        controls.append((*key,b["reference_ms"],a["plain_wall_ms"],a["sampled_wall_ms"],a["cpu_ms"],b["step_ms"]))
    k=("scene","source","round","engine")
    write_csv(out/"cross-batch-search-pc.csv",(*k,"operation","batch_unit","batch_n_frame","lanes_per_geometric_row",
              "batch_wall_ms","assigned_pc_cpu_ms","search_wall_ms"),result)
    write_csv(out/"cross-controls.csv",(*k,"clean_wall_ms","observer_wall_ms","sampled_observer_wall_ms",
              "sampled_observer_cpu_ms","batch_wall_ms"),controls)
    descriptions={(r[0],r[1],r[3]):[] for r in result}
    for r in controls: descriptions[r[0],r[1],r[3]].append(float(r[5])-float(r[4]))
    lines=["## Сверка цен трёх независимых приборов", "",
           "Для всех 40 запусков совпали SHA-256 входа KPSTATE1, установленного состояния и TRACE. Количества "
           "входных пар согласованы со счётчиком маршрутов. Выданные фазам геометрические строки и тела согласованы "
           "с измерителем подготовленных ограничений. В cross-batch-search-pc.csv рядом записаны отдельные часы "
           "полной физической процедуры в batch, выбранные адреса PC в CPU-мс и полная процедура search. "
           "Их нельзя складывать. Кандидатная выборка PC исключает общие GJK, которые также вызывает CCD; "
           "имя кандидата у Box3D означает активный контакт, у K — пару с допустимыми габаритами.", "",
           "Только clean отключает материализацию площадок и наблюдателя. Пять повторов каждого образа "
           "образуют разные серии. Здесь разница их средних служит контролем масштаба прибора.", "",
           "| Сцена / лента / движок | Среднее время observer минус clean, мс/кадр |","|---|---:|"]
    for key,values in sorted(descriptions.items()): lines.append("| "+"/".join(key)+f" | {mean(values):.4f} |")
    (out/"cross-check.md").write_text("\n".join(lines)+"\n")
    if raw:
        common.assign_gjk(pc,pc_path,raw,out)
    common.report(pc,search,table(pc_path/"pc-whole-coverage.csv"),batch,out)


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("pc_tables",type=Path)
    parser.add_argument("batch_tables",type=Path)
    parser.add_argument("output",type=Path)
    parser.add_argument("--raw",type=Path,help="directory with the measured search-count, batch and sample outputs")
    args=parser.parse_args()
    args.output.mkdir(parents=True,exist_ok=True)
    cross(args.pc_tables,args.batch_tables,args.output,args.raw)
