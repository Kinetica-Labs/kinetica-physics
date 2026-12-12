"""Partition otherwise contextless GJK addresses only in frames with one possible caller."""
import csv
from collections import Counter

from box3d_atom_results import FRAMES


def locations(path):
    sites=set()
    with path.open(newline="") as f:
        for row in csv.DictReader(f):
            if row["operation"]=="search.gjk_unplaced":
                sites.add((row["engine"],int(row["relax"]),int(row["exe_offset_or_external_module"],16)))
    return sites


def counts(path,operations,column):
    values=[0]*FRAMES
    seen=set()
    with path.open(newline="") as f:
        for row in csv.DictReader(f):
            op=row["operation"]
            if op in operations:
                frame=int(row["frame"])
                if not 0<=frame<FRAMES or (frame,op) in seen: raise ValueError(f"{path}: invalid frame or duplicate")
                values[frame]+=int(row[column])
                seen.add((frame,op))
    if len(seen)!=FRAMES*len(operations): raise ValueError(f"{path}: missing counter")
    return values


def attribution(root,key,sites,pc):
    scene,source,circle,engine=key
    tag=f"{circle}-{scene}-{source}-{engine}"
    swept=counts(root/f"batch-{tag}.batch.csv",{"k_finish_motion" if engine=="ours" else "b_solve_continuous"},
                 "aux" if engine=="ours" else "n")
    fresh=counts(root/f"search-count-{tag}.search.csv",{"gjk_far","gjk_near"} if engine=="ours" else {"gjk_distance"},"calls")
    hist=Counter()
    with (root/f"sample-{tag}.pc.csv").open(newline="") as f:
        for row in csv.DictReader(f):
            if row["module"]=="[exe]" and (engine,int(row["relax"]),int(row["offset"],16)) in sites:
                i=int(row["frame"])
                bucket=("no_caller","only_discrete","only_ccd","both")[(fresh[i]>0)+2*(swept[i]>0)]
                hist[bucket]+=1
    original=int(pc.get("search.gjk_unplaced",{}).get("samples",0))
    if sum(hist.values())!=original: raise ValueError(f"{key}: PC lookup disagrees with original GJK total")
    return hist
