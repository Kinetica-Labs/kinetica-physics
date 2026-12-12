"""Link a separate contact-packet counter against the exact same prepared libraries and replay drivers."""
import argparse
import csv
import hashlib
import json
import os
from pathlib import Path
import subprocess

from box3d_linux_live_search import check, flags_for


def symbol(archive):
    listing=subprocess.check_output(["nm","-g","--defined-only",str(archive)],text=True)
    names=[fields[2] for line in listing.splitlines() if len(fields:=line.split())==3 and
           fields[1]=="T" and "boxstep14updateSchedule" in fields[2]]
    if len(names)!=1:
        raise ValueError(f"requires one definition of updateSchedule in {archive}: {names}")
    return names[0]


def build(args):
    out=args.out.resolve()
    out.mkdir(parents=True,exist_ok=True)
    eng=Path("validation/engines").resolve()
    ref=Path(os.environ.get("KP_BOX_REF","research/refs/box3d")).resolve()
    cpp=["-std=c++17","-O3","-DNDEBUG","-ffp-contract=off","-DKP_ATOM_PREPARED_COUNTS","-I"+str(eng)]
    kin_flags=["-Iinclude","-Isrc/dynamics/box_step"]
    box_flags=flags_for(args.box,"box3d","C")
    box_abi=["-DBOX3D_DOUBLE_PRECISION"] if "-DBOX3D_DOUBLE_PRECISION" in box_flags else []
    names={"ours":symbol(args.kin),"box":"b3PrepareContacts_Overflow"}
    check(["g++",*cpp,*kin_flags,"-DKP_ATOM_UPDATE_SCHEDULE="+names["ours"],"-c",eng/"AtomSolverSchedule.cpp","-o",out/"ours.o"])
    check(["gcc",*box_flags,"-I"+str(ref/"src"),"-I"+str(eng),"-x","c","-c",eng/"AtomSolverBox.cpp","-o",out/"box.o"])
    hashes={}
    for engine,source,lib,flags in (("ours","ours.cpp",args.kin,kin_flags),
                                    ("box","box3d.cpp",args.box,["-I"+str(ref/"include"),*box_abi])):
        exe=out/(engine+".next")
        check(["g++",*cpp,*flags,args.harness/"src"/source,out/(engine+".o"),"-Wl,--wrap="+names[engine],lib,"-lpthread","-o",exe])
        hashes[engine]=hashlib.sha256(exe.read_bytes()).hexdigest()
    for engine in names:
        (out/(engine+".next")).replace(out/engine)
    (out/"images.json").write_text(json.dumps(dict(sha256=hashes,symbols=names),indent=2)+"\n")


def summarize(path, controls, engine, frames=600):
    with path.open(newline="") as f:
        data=[{key:int(value) for key,value in row.items()} for row in csv.DictReader(f)]
    with controls.open(newline="") as f:
        rows=list(csv.DictReader(f))
    if len(data)!=frames or len(rows)!=frames:
        raise ValueError("incomplete packet or control frames")
    patch_field="patches" if engine=="ours" else "manifolds"
    for frame,(p,control) in enumerate(zip(data,rows)):
        if p["frame"]!=frame or int(control["frame"])!=frame or any(value<0 for value in p.values()):
            raise ValueError(f"invalid counts in frame {frame}")
        if p["wide_patches"]+p["scalar_patches"]-p["zero_point_patches"]!=int(control[patch_field]):
            raise ValueError(f"positive patch count differs from unwrapped comparator at {frame}")
        if p["wide_rows"]+p["scalar_rows"]!=int(control["rows"]):
            raise ValueError(f"row count differs from unwrapped comparator at {frame}")
        if 8*p["packets"]!=p["wide_patches"]+p["dummy_patches"]:
            raise ValueError(f"lost contact lanes in frame {frame}")
        if 8*p["vector_iterations"]!=p["wide_rows"]+p["short_rows"]+p["dummy_rows"]:
            raise ValueError(f"lost point lanes in frame {frame}")
    totals={key:sum(p[key] for p in data) for key in data[0] if key!="frame"}
    total_rows=totals["wide_rows"]+totals["scalar_rows"]
    lanes=8*totals["vector_iterations"]
    ratio=lambda n,d: n/d if d else None
    return dict(frames=frames,counts=totals,per_frame={k:v/frames for k,v in totals.items()},
                live_wide_row_fraction=ratio(totals["wide_rows"],lanes),
                scalar_row_fraction=ratio(totals["scalar_rows"],total_rows),
                executed_row_lanes_per_geometric_row=ratio(lanes+totals["scalar_rows"],total_rows))


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("harness",type=Path)
    parser.add_argument("kin",type=Path,nargs="?")
    parser.add_argument("box",type=Path,nargs="?")
    parser.add_argument("out",type=Path,nargs="?")
    parser.add_argument("--summarize",choices=["ours","box"],
                        help="give the packet CSV and unwrapped packing or Box3D stages CSV as the first two paths")
    args=parser.parse_args()
    if args.summarize:
        if not args.kin or args.box or args.out: parser.error("expected packet CSV and unwrapped control CSV")
        print(json.dumps(summarize(args.harness,args.kin,args.summarize),indent=2))
    else:
        if not all((args.kin,args.box,args.out)): parser.error("expected harness, two static libraries and destination")
        build(args)
