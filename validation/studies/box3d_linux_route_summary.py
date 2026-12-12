"""Join dynamic candidate routes and the positive prepared shape pairs on the specified common-input frames."""
import argparse
from collections import Counter
import csv
import json
from pathlib import Path


KEY = ("body_a","body_b","part_a","part_b")


def read(path, frames, routes):
    tables={frame:{} for frame in frames}
    with path.open(newline="",encoding="utf-8") as file:
        rows=csv.DictReader(file)
        for row in rows:
            frame=int(row["frame"])
            if frame not in tables:
                if routes:
                    raise ValueError(f"unplanned frame {frame} in {path}")
                continue
            key=tuple(int(row[name]) for name in KEY)
            if key in tables[frame] or key[0]>=key[1]:
                raise ValueError(f"duplicate or non-canonical key {key} at {path}/{frame}")
            if not routes and not 0<int(row["rows"])<=4:
                raise ValueError(f"not a solved convex manifold at {path}/{frame}/{key}")
            tables[frame][key]=row["operation"] if routes else {
                "rows":int(row["rows"]), "min_gap_m":float(row["min_gap_m"]),
                "deepest_feature":int(row["deepest_feature"]), "normal":[float(row[c]) for c in ("nx","ny","nz")],
                "recycled_patch":int(row["recycled_patch"]), "persisted_point":int(row["persisted_point"])}
    return tables


def report(args):
    frames=set(int(x) for x in args.frames.split(","))
    k,b=(read(path,frames,True) for path in (args.route_k,args.route_b))
    kp,bp=(read(path,frames,False) for path in (args.live_k,args.live_b))
    groups=[]
    witnesses=[]
    for f in sorted(frames):
        counts=Counter()
        for key in sorted(set(k[f])|set(b[f])|set(kp[f])|set(bp[f])):
            left,right=kp[f].get(key),bp[f].get(key)
            sides="both" if left and right else "K-only" if left else "B-only" if right else "neither"
            kl,bl=k[f].get(key,"not_visited"),b[f].get(key,"not_visited")
            group=(sides,kl,bl)
            counts[group]+=1
            if counts[group]==1:
                witnesses.append(dict(frame=f,**dict(zip(KEY,key)),solved=sides,route_k=kl,route_b=bl,kinetica=left,box3d=right))
        if sum(n for (group,_,_),n in counts.items() if group in ("K-only","both"))!=len(kp[f]):
            raise ValueError("Kinetica shape pair accounting failed")
        if sum(n for (group,_,_),n in counts.items() if group in ("B-only","both"))!=len(bp[f]):
            raise ValueError("Box3D shape pair accounting failed")
        groups.extend((f,*group,n) for group,n in sorted(counts.items()))
    args.output.mkdir(parents=True,exist_ok=True)
    with (args.output/"routes.csv").open("w",newline="",encoding="utf-8") as file:
        writer=csv.writer(file)
        writer.writerow(("frame","solved","route_k","route_b","pairs"))
        writer.writerows(groups)
    with (args.output/"witnesses.jsonl").open("w",encoding="utf-8") as file:
        for row in witnesses:
            file.write(json.dumps(row,separators=(",",":"))+"\n")


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    for name in ("route_k","route_b","live_k","live_b","output"):
        parser.add_argument(name,type=Path)
    parser.add_argument("--frames",required=True)
    report(parser.parse_args())
