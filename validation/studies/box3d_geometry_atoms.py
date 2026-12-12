"""Общий KPSTATE1 для двух ревизий геометрии и независимого замороженного прибора."""
import argparse
import csv
import hashlib
import json
import math
import struct
import tarfile
from collections import defaultdict
from datetime import datetime
from pathlib import Path
from statistics import mean, stdev

REVISIONS = {"a378c2e": "a378c2efe760b8843c741c06d2644b5d226409dd",
             "bf24ca6": "bf24ca621df9fdee9970d0f2e36a1f19b91cb015",
             "0ff5a03": "0ff5a03b389e1c65e02205546682b5f42f68c590"}
FROZEN = {"pose_contacts.cpp": "666714736c39b88816c599f9e1e3968063d3e7d8c93c1ec7386f9d7b9593c8be",
          "PoseContactWitness.h": "a0e94968bb49b9a0e8532d331723f9796ff1427427b722a4c8b30c42ef2c20ee"}
KERNEL_INPUTS = ("pose_contacts.cpp", "PoseContactWitness.h", "PoseContactAtoms.h")


def digest(data):
    return hashlib.sha256(data).hexdigest()


def save(path, value):
    path.write_text(json.dumps(value, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")


def load(path):
    return json.loads(path.read_text(encoding="utf-8-sig"))


def archive(path, tag):
    with tarfile.open(path, "r:gz") as t:
        t.next()
        if t.pax_headers.get("comment") != REVISIONS[tag]:
            raise ValueError(f"{path}: git archive must identify {REVISIONS[tag]}")


def parent(path, states):
    names={"images.json"}
    for scene in ("heap-64","heapb-64"):
        for source in ("ours","box"):
            stem=f"{scene}-{source}"
            names.update((stem+".kpstate",f"capture-{stem}.json"))
    seen=set()
    with tarfile.open(path,"r|gz") as t:
        for member in t:
            name=member.name.removeprefix("./")
            if name not in names:
                continue
            if name in seen or not member.isfile() or digest(t.extractfile(member).read())!=digest((states/name).read_bytes()):
                raise ValueError(f"parent archive and state folder disagree: {name}")
            seen.add(name)
    if seen!=names:
        raise ValueError(f"missing parent entries: {names-seen}")


# Только этот драйвер меняет момент чтения. Штатный POSES_OUT и его исходный main сохраняются отдельно.
PREFIX = r'''
#define main frozenPostStepEntry
#include "pose_contacts.cpp"
#undef main
#include <map>
#include <cstdint>
#include <fstream>
#include <iostream>

static void readPreStep(Replay& replay, std::ifstream& file, std::ofstream& proof, int frame) {
    std::string row;
    if (!std::getline(file,row) || !replay.read(row)) throw std::runtime_error("missing pre-step pose");
    const auto marker=uint32_t(frame);
    proof.write(reinterpret_cast<const char*>(&marker),sizeof(marker));
    for (const auto& p: replay.poses) {
        const auto& x=p.position; const auto& q=p.orientation;
        const float coords[]={float(x.x),float(x.y),float(x.z),float(q.w),float(q.x),float(q.y),float(q.z)};
        proof.write(reinterpret_cast<const char*>(coords),sizeof(coords));
        const double loaded[]={x.x,x.y,x.z,q.w,q.x,q.y,q.z};
        for(int i=0;i<7;++i) if(double(coords[i])!=loaded[i]) throw std::runtime_error("pose text lost binary32 precision");
    }
}
'''
KEYS = r'''
using KeyPlan=std::map<int,std::vector<Key>>;
static KeyPlan readPlan(const char* path) {
    KeyPlan plan; std::ifstream file(path); int f; Key k{};
    while(file>>f>>k[0]>>k[1]>>k[2]>>k[3]) plan[f].push_back(k);
    if(!file.eof()) throw std::runtime_error("bad key plan");
    return plan;
}
static void checkKeys(poseatoms::Frame& probe,const std::vector<Key>& keys,int frame,std::ostream& out) {
    const kp::StepMemory scratch;
    auto& geo=probe.geo; geo.place(probe.replay);
    std::vector<poseatoms::Pair> pairs;
    for (auto k:keys) {
        const auto& a=probe.replay.reference.shape(k[0],k[2]); const auto& b=probe.replay.reference.shape(k[1],k[3]);
        pairs.emplace_back(int(&a-geo.shapes.data()),int(&b-geo.shapes.data()));
    }
    const poseatoms::KGroups groups(geo,pairs);
    poseatoms::KQueries ours(geo,pairs,groups); poseatoms::NativeQueries box(geo,pairs);
    poseatoms::Meter m; ours.run(m); box.fresh(m);
    for(size_t i=0;i<pairs.size();++i) {
        const auto a=ours.result[i], b=poseatoms::SATHistory::first(box.result[i]);
        out<<frame; for(int id:keys[i]) out<<','<<id;
        out<<','<<kp::overlapping(geo.bounds[pairs[i].first],geo.bounds[pairs[i].second])
           <<','<<a.count<<','<<a.feature<<','<<a.gap<<','<<b.count<<','<<b.feature<<','<<b.gap<<'\n';
    }
}
'''
ENTRY = r'''
int main(int argc,char** argv) {
    if(argc!=7) return 2;
    const auto scene=editorScene(argv[2]);
    if(scene.boxes.empty() || !scene.joints.empty()) return 2;
    const std::string mode=argv[1];
    std::ifstream input(argv[3]); std::ofstream out(argv[4]); std::ofstream proof(argv[5],std::ios::binary);
    if(!input || !out || !proof) return 3;
    out<<std::setprecision(17);
    SETUP
    for(int f=0;f<600;++f) {
        readPreStep(REPLAY,input,proof,f);
        SAMPLE
    }
    FINISH
    std::string tail; out.close(); proof.close();
    return !out || !proof || std::getline(input,tail) || input.bad() ? 3 : 0;
}
'''
PROBE = ENTRY.replace("SETUP", r'''
    if(mode!="atoms" && mode!="keys") return 2;
    poseatoms::Frame state(scene);
    const auto plan=mode=="keys" ? readPlan(argv[6]) : KeyPlan{};
    const std::string first=argv[6];
    if(mode=="atoms" && first!="ours" && first!="box") return 2;
    if(mode=="keys") out<<"frame,body_a,body_b,part_a,part_b,common_candidate,k_count,k_feature,k_gap,b_count,b_feature,b_gap\n";
    else out<<"frame,suite,engine,operation,calls,accepted,points_or_iterations,ns,check\n";
''').replace("REPLAY", "state.replay").replace("SAMPLE", r'''
        if(mode=="atoms") state.measure(out,f,(first=="box")!=(f%2!=0));
        else if(auto at=plan.find(f);at!=plan.end()) checkKeys(state,at->second,f,out);
''').replace("FINISH", "")
WITNESS = ENTRY.replace("SETUP", r'''
    if(mode!="witness") return 2;
    Replay state(scene); std::ofstream details(argv[6]); if(!details) return 3;
    details<<std::boolalpha<<std::setprecision(17);
    out<<"frame,original,matched,reference,original_matched,matched_reference\n";
''').replace("REPLAY", "state").replace("SAMPLE", "state.count(out,f,&details);").replace(
              "FINISH", "details.close(); if(!details) return 3;")


def prepare(harness, frozen, dest):
    for name in KERNEL_INPUTS:
        data = (harness / name).read_bytes()
        (dest / "probe" / name).write_bytes(data)
    for name, expected in FROZEN.items():
        data = (frozen / name).read_bytes()
        if digest(data) != expected:
            raise ValueError(f"frozen 0ff5a03 witness mismatch in {name}")
        (dest / "witness" / name).write_bytes(data)
    (dest / "probe" / "driver.cpp").write_text(PREFIX + KEYS + PROBE, encoding="ascii")
    (dest / "witness" / "driver.cpp").write_text(PREFIX + WITNESS, encoding="ascii")


def poses(source, output, manifest):
    proof = hashlib.sha256()
    with source.open("rb") as f, output.open("w", encoding="ascii", newline="\n") as out:
        magic, count, frames = struct.unpack("<8sII", f.read(16))
        if magic != b"KPSTATE1" or frames != 600 or not count or source.stat().st_size != 16 + frames*(4+52*count):
            raise ValueError(f"invalid KPSTATE1 size: {source}")
        selected = {}
        for frame in range(frames):
            marker = f.read(4)
            if marker != struct.pack("<I", frame):
                raise ValueError(f"wrong frame {frame}")
            coords = bytearray()
            values = []
            for _ in range(count):
                record = f.read(52)
                floats = struct.unpack("<13f", record)
                if not all(map(math.isfinite, floats)) or abs(sum(x*x for x in floats[3:7])-1) > 1e-5:
                    raise ValueError(f"invalid state at frame {frame}")
                coords.extend(record[:28])
                values.extend(format(x, ".17g") for x in floats[:7])
            proof.update(marker + coords)
            if frame in (0, 299, 599):
                selected[frame] = digest(marker + coords)
            out.write(" ".join(values) + "\n")
    save(manifest, dict(frames=frames, bodies=count, phase="before_step", pose_sha=digest(output.read_bytes()),
                        state_sha=digest(source.read_bytes()), proof_sha=proof.hexdigest(), frame_sha=selected))


def selected(stem):
    keys = {}
    seen_masks=set()
    with stem.with_suffix(".jsonl").open(encoding="utf-8") as f, stem.with_suffix(".csv").open() as counts:
        rows = list(csv.DictReader(counts))
        snapshots = [json.loads(line) for line in f]
    if len(rows) != 600 or len(snapshots) != 600:
        raise ValueError("incomplete external witness")
    for frame, (row, data) in enumerate(zip(rows, snapshots)):
        masks=data["mask_counts"]
        projections=[sum(n for i,n in enumerate(masks) if i & mask == mask) for mask in (1,2,4,3,6)]
        if [int(v) for v in row.values()] != [frame, *projections] or data["frame"] != frame:
            raise ValueError(f"external counts disagree: {stem} at {frame}")
        required={m for m in range(1,8) if masks[m] and (m not in seen_masks or frame in (0,299,599))}
        if sorted(v["mask"] for v in data["samples"])!=sorted(required):
            raise ValueError(f"missing or duplicated external counterexample {stem} at {frame}")
        for s in data["samples"]:
            key = (frame, *s["key"])
            m=s["mask"]
            if key in keys or s["first_seen"]!=(m not in seen_masks):
                raise ValueError("invalid external witness sequence")
            for bit,group in ((1,"original"),(2,"matched"),(4,"native")):
                g=s[group]
                if g["collected"]!=bool(m&bit) or len(g["points"])!=g["fresh_points"]:
                    raise ValueError("invalid membership mask or point count")
            keys[key]=s
        seen_masks.update(required)
    if not keys:
        raise ValueError(f"no witness keys in heap trajectory {stem}")
    return keys


def key_plan(stem, path):
    with path.open("w", encoding="ascii") as f:
        for key in sorted(selected(stem)):
            f.write(" ".join(map(str, key)) + "\n")


def validate_keys(stem, path):
    expected=selected(stem)
    first=load(stem.with_suffix(".json")); second=load(path.with_suffix(".json"))
    if first["exe_sha"]==second["exe_sha"] or any(first[k]!=second[k] for k in ("scene_sha","state_sha","pose_sha","proof_sha","revision")):
        raise ValueError("external programs or common poses differ from the contract")
    if (first["sha256"]["jsonl"].lower()!=digest(stem.with_suffix(".jsonl").read_bytes()) or
            first["sha256"]["csv"].lower()!=digest(stem.with_suffix(".csv").read_bytes()) or
            second["sha256"]["csv"].lower()!=digest(path.read_bytes())):
        raise ValueError("external witness evidence changed")
    totals=defaultdict(int)
    with path.open() as f:
        for row in csv.DictReader(f):
            key=tuple(int(row[k]) for k in ("frame","body_a","body_b","part_a","part_b"))
            sample=expected.pop(key)
            totals[sample["mask"]]+=1
            for side, group in (("k","original"),("b","native")):
                points=sample[group]["points"]
                first=0
                if points and side=="k":
                    first=points[0]["feature"]
                elif points:
                    for byte in points[0]["raw_feature"]:
                        first=(first<<8)|byte
                gap=float(points[0]["gap_m"]) if points else 0
                observed = int(row[side+"_count"]), int(row[side+"_feature"]), float(row[side+"_gap"])
                if observed != (len(points), first, gap):
                    raise ValueError(f"{stem} {key} {side}: independent count/feature/gap mismatch {observed}, {len(points), first, gap}")
    if expected:
        raise ValueError(f"{len(expected)} missing external keys")
    label=stem.name.removeprefix("witness-")
    save(stem.parent/f"cross-check-{label}.json", dict(accepted=len(totals)>0, samples_by_mask=totals,
         frame_pose_sha=first["proof_sha"],probe_sha=second["exe_sha"],frozen_witness_sha=first["exe_sha"],
         witness_sha=first["sha256"]["jsonl"],key_results_sha=second["sha256"]["csv"]))


def admission(meta):
    loads=meta["loads"]
    for name in ("first","second"):
        sample=loads[name]
        if set(sample)!={"12","13"} or any(not 0<=value<=25 for value in sample.values()):
            raise ValueError("unadmitted CPU sample")
    def stamp(x):
        return datetime.fromisoformat(x.replace("Z","+00:00"))
    if (stamp(loads["second_utc"])-stamp(loads["first_utc"])).total_seconds()<0.7:
        raise ValueError("processor samples under 700 ms apart")
    start,end=stamp(meta["start_utc"]),stamp(meta["end_utc"])
    if stamp(loads["second_utc"])>start or end<=start or meta["threads"]!=1 or meta["mask"]!=8192:
        raise ValueError("invalid launch metadata")
    return start,end


def register(meta,root,schedule):
    name,scene,source,r=(meta[k] for k in ("revision","scene","source","round"))
    s=("heap-64","heapb-64").index(scene); p=("ours","box").index(source)
    version=("a378c2e","bf24ca6").index(name); position=meta["position"]
    if version!=(s+p+r-1+position)%2 or meta["first_at_even_frame"]!=("ours","box")[(s+p+r-1)%2]:
        raise ValueError("changed revision/engine order")
    marker=(scene,source,r,position)
    if marker in schedule or position not in (0,1):
        raise ValueError("duplicate or missing round slot")
    schedule[marker]=admission(meta)
    if meta["exe_sha"]!=load(root/f"images-{name}.json")["executables"]["probe"]["sha"]:
        raise ValueError("timed replay does not identify its probe")
    return [name,scene,source,r]


def timings(file,meta):
    if meta["sha256"]["csv"].lower()!=digest(file.read_bytes()):
        raise ValueError(f"changed {file}")
    samples=defaultdict(lambda: [0,0,0,0.0])
    seen=defaultdict(set); counts={"K":[0]*600,"B":[0]*600}
    with file.open() as f:
        for r in csv.DictReader(f):
            idx=(r["suite"],r["engine"],r["operation"])
            frame=int(r["frame"]); ns=float(r["ns"]); check=float(r["check"])
            if frame in seen[idx] or not (0<=frame<600 and math.isfinite(ns) and ns>=0 and math.isfinite(check)):
                raise ValueError(f"invalid frame {frame} {idx}")
            seen[idx].add(frame)
            if idx[0]=="wall" and not 0<=check<=1:
                raise ValueError("overlapping timings")
            vals=samples[idx]
            for i,c in enumerate(("calls","accepted","points_or_iterations")):
                vals[i]+=int(r[c])
            vals[3]+=ns
            if idx[0]=="fresh" and (idx[1]=="B" or idx[2] in ("hull_incident_patch","static_hull_full","rounded_full")):
                counts[idx[1]][frame]+=int(r["accepted"])
    if not seen or any(len(seq)!=600 for seq in seen.values()):
        raise ValueError(f"incomplete atom series {file}")
    return samples,counts


def write_ratios(root,reduced):
    pairs=defaultdict(dict)
    for rev,scene,source,r,suite,engine,op,_,_,_,ns,_ in reduced:
        if suite=="wall":
            pairs[(rev,scene,source,op,r)][engine]=ns
    groups=defaultdict(dict)
    for (*group,r),pair in pairs.items():
        groups[tuple(group)][r]=pair["K"]/pair["B"]
    if len(groups)!=16:
        raise ValueError("required 2 revisions x 2 scenes x 2 state sources x 2 atom blocks")
    with (root/"ratios.csv").open("w",newline="",encoding="ascii") as f:
        w=csv.writer(f);w.writerow(("revision","scene","source","fresh_block","rounds","K_over_B","L95","U95"))
        for group,scores in sorted(groups.items()):
            if set(scores)!=set(range(1,6)):
                raise ValueError("required 5 paired rounds")
            avg=mean(scores.values());half=2.776*stdev(scores.values())/math.sqrt(5)
            w.writerow([*group,5,avg,avg-half,avg+half])


def results(root):
    reduced=[];schedule={}
    with (root/"fresh-vs-collector.csv").open("w",newline="",encoding="ascii") as f:
        diff=csv.writer(f);diff.writerow(("revision","scene","source","round","frame","K_fresh","K_collector","B_fresh","B_collector"))
        for log in sorted(root.glob("timing-*.json")):
            meta=load(log);tags=register(meta,root,schedule)
            samples,counts=timings(log.with_suffix(".csv"),meta)
            label="-".join(tags[:3])
            with (root/f"witness-{label}.csv").open() as original:
                for frame,row in enumerate(csv.DictReader(original)):
                    diff.writerow([*tags,frame,counts["K"][frame],row["original"],counts["B"][frame],row["reference"]])
                    if int(row["reference"])!=counts["B"][frame]:
                        raise ValueError(f"{label} frame {frame}: native fresh set size differs from independent collector")
            for key,(calls,accepted,points,ns) in samples.items():
                reduced.append([*tags,*key,calls,accepted,points,ns,ns/calls if calls else ""])
    if len(schedule)!=40 or any(schedule[s,p,r,1][0]<end for (s,p,r,slot),(_,end) in schedule.items() if slot==0):
        raise ValueError("wrong count or order of paired runs")
    with (root/"atom-totals.csv").open("w",newline="",encoding="ascii") as f:
        w=csv.writer(f);w.writerow(("revision","scene","source","round","suite","engine","operation","calls","accepted","points_or_iterations","ns","ns_per_call"));w.writerows(reduced)
    write_ratios(root,reduced)


if __name__=="__main__":
    ap=argparse.ArgumentParser(description=__doc__)
    sp=ap.add_subparsers(dest="verb",required=True)
    actions={"archive":(archive,("path","tag")), "parent":(parent,("path","states")), "prepare":(prepare,("harness","frozen","dest")),
             "poses":(poses,("source","output","manifest")), "plan":(key_plan,("stem","path")),
             "check":(validate_keys,("stem","path")), "results":(results,("root",))}
    for key,(_,args) in actions.items():
        sub=sp.add_parser(key)
        for name in args:
            sub.add_argument(name,type=str if name=="tag" else Path)
    data=vars(ap.parse_args());actions[data.pop("verb")][0](**data)
