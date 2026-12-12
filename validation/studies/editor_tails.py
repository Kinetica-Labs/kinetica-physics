"""Покадровые времена, попарные интервалы и вклады стадий на одних и тех же номерах кадров."""
import argparse
import csv
import math
import re
import sys
from pathlib import Path
from statistics import mean, median, stdev
from zipfile import ZipFile

SCENES = ("editor-scene","editor-bounded","heap-8","heap-27","heap-64","heapb-27","heapb-64")
METRICS = ("p50", "p99", "max")
T975 = {2:12.7062, 3:4.30265, 4:3.18245, 5:2.77645, 10:2.26216, 15:2.14479, 20:2.09302, 25:2.06390}
COARSE = ("separation","impact","forces","motion","pairs","prepare","warm","joints","normals","recheck","friction","memory")

class Source:
    def __init__(self, path):
        self.path = Path(path)
        self.zip = None if self.path.is_dir() else ZipFile(self.path)
    def lines(self, name):
        b = self.zip.read(name) if self.zip else (self.path/name).read_bytes()
        return b.decode("utf-16" if b[:2] in (b"\xff\xfe",b"\xfe\xff") else "utf-8-sig").splitlines()
    def csv(self, name):
        rows=list(csv.DictReader(self.lines(name)))
        if len(rows)!=600 or any(int(x["frame"])!=i for i,x in enumerate(rows)): raise ValueError(name)
        values=[{k:float(v) for k,v in x.items()} for x in rows]
        if any(not math.isfinite(v) or v < 0 for x in values for v in x.values()): raise ValueError(name)
        return values

def interval(values):
    n=len(values)
    if n<2: return (values[0],None,None)
    c=mean(values); radius=T975[n]*stdev(values)/math.sqrt(n)
    return c,c-radius,c+radius

def quantiles(times):
    d=sorted(times)
    return d[300],d[594],d[-1]

def floor(rows):
    return list(map(min,zip(*rows)))

def top(times):
    return sorted(range(600),key=lambda i:(-times[i],i))[:6]

def verify_snapshots(src, stem, latest):
    samples = src.lines(stem + ".loads")[0].split()
    if len(samples) != 2 or samples[-1] != latest:
        raise ValueError(stem + " processor samples")
    for sample in samples:
        pair = sample.split("/")
        if len(pair) != 2 or any(not 0 <= int(v) <= 25 for v in pair):
            raise ValueError(stem + " processor load")

def timing(src, group, modes, count):
    times={}; loads={}
    for s in SCENES:
        for m in modes:
            times[s,m]=[]
            for n in range(1,count+1):
                stem=f"{group}-time/{n}-{s}-{m}"
                r,scene,mode,load=src.lines(stem+'.ok')[0].split()
                c,h=map(int,load.split('/'))
                if (int(r),scene,mode)!=(n,s,m) or not 0<=c<=25 or not 0<=h<=25: raise ValueError(stem)
                if group == "comparison": verify_snapshots(src, stem, load)
                raw=list(csv.reader(src.lines(stem+'.times')))
                if len(raw)!=600 or any(int(i)!=k for k,(i,v) in enumerate(raw)): raise ValueError(stem)
                ts=[float(v) for i,v in raw]
                if not all(math.isfinite(t) and t>0 for t in ts): raise ValueError(stem)
                summary=next(x for x in src.lines(stem+'.log') if 'медиана' in x)
                p50,_,p99,worst,_=map(float,re.findall(r'\d+\.\d+',summary))
                if any(abs(a-b)>.000501 for a,b in zip(quantiles(ts),(p50,p99,worst))): raise ValueError(stem+" timer")
                times[s,m].append(ts);loads[s,m,n]=(c,h)
    return times,loads

def rounded(output):
    return tuple(round(float(v),7) if isinstance(v,float) else v for v in output)

def summarize(times, loads, modes, n, report, write):
    if report=="summary":
        write(("scene","engine","rounds","raw_p50_ms","raw_p99_ms","raw_max_ms","floor_p50_ms","floor_p99_ms","floor_max_ms","floor_top6_frames","worst_min_frame","same_raw_worst","mean_shared_top6"))
    elif report=="runs":write(("scene","engine","round","p50_ms","p99_ms","max_ms","worst_frame","top6","shared_top6","core13_pct","core12_pct"))
    else:write(("scene","engine","frame","min_ms","median_ms","max_ms","raw_top6_rounds","raw_max_rounds"))
    for s in SCENES:
        for m in modes:
            rows=times[s,m]; lower=floor(rows); selected=top(lower); peaks=[top(row) for row in rows]
            counts=[len(set(x)&set(selected)) for x in peaks]; q=list(map(quantiles,rows))
            if report=="summary":
                write(rounded((s,m,n,median(x[0] for x in q),median(x[1] for x in q),max(x[2] for x in q),
                               *quantiles(lower),' '.join(map(str,selected)),selected[0],sum(p[0]==selected[0] for p in peaks),mean(counts))))
            elif report=="runs":
                for r,ids in enumerate(peaks,1):
                    write(rounded((s,m,r,*q[r-1],ids[0],' '.join(map(str,ids)),counts[r-1],*loads[s,m,r])))
            else:
                for i,t in enumerate(zip(*rows)):
                    write(rounded((s,m,i,min(t),median(t),max(t),sum(i in p for p in peaks),sum(i==p[0] for p in peaks))))

def ratios(times,modes,write):
    write(("scene","engine","reference","estimator","metric","samples","ratio","lower95","upper95"))
    for s in SCENES:
        for m in modes[:-1]:
            for ref in (["box","base"] if m=="after" and "base" in modes else ["box"]):
                a,b=times[s,m],times[s,ref]
                for label,aa,bb in (("raw",a,b),("floor5",[floor(a[i:i+5]) for i in range(0,len(a),5)],[floor(b[i:i+5]) for i in range(0,len(b),5)])):
                    for k,metric in enumerate(METRICS):
                        values=[quantiles(x)[k]/quantiles(y)[k] for x,y in zip(aa,bb)]
                        write(rounded((s,m,ref,label,metric,len(values),*interval(values))))

def profile(src,group,modes,count):
    result={}
    for s in SCENES:
        for m in modes:
            for r in range(1,count+1):
                stem=f"{group}-profile/{r}-{s}-{m}"
                rr,ss,mm,ll=src.lines(stem+'.ok')[0].split();c,h=map(int,ll.split('/'))
                if (int(rr),ss,mm)!=(r,s,m) or max(c,h)>25 or min(c,h)<0:raise ValueError(stem)
                if group == "comparison": verify_snapshots(src, stem, ll)
                fine=src.csv(stem+'.probe')
                if m=="box":native=src.csv(stem+'.box')
                else:
                    coarse=[line.split() for line in src.lines(stem+'.stages')]
                    if len(coarse)!=600 or any(len(row)!=14 for row in coarse):raise ValueError(stem)
                    native=[dict(zip(COARSE,map(float,row))) for row in coarse]
                result[s,m,r]=[components(m,f,b) for f,b in zip(fine,native)]
    return result

def components(m,f,b):
    vals={k:f[k+"_ms"] for k in ("gjk","sat","clip","carry")}
    vals.update({k:f[k] for k in ("gjk_calls","sat_calls","fresh","empty_pairs","gjk_iterations","remote_witness")})
    vals["clock_ns"]=f["empty_scope_ns"]
    vals["probe_calls"]=sum(v for k,v in f.items() if k.endswith("_calls"))
    if m=="box":
        vals.update(broad=b["pairs"],geometry=b["pairs"]+b["collide"],collide=b["collide"],solve=b["solve"],prepare=b["prepare"],
                    normals_friction=b["push"]+b["relax"]+b["bounce"],motion=b["motion"],warm=b["warm"],total=b["step"],
                    tracked_pairs=b["contacts"],active_contacts=b["manifolds"],rows=b["rows"],transferred=b["recycled"],sat_hits=b["sat_hits"],
                    broad_body=None,part_bounds=None,body_pairs=None,part_pairs=None,normals=None,friction=None,follow=None,distance_cache=None,
                    plane=None,manifold=None,witnesses=None,far_gjk=None,overlap_gjk=None)
        for field in ("setup", "velocities", "push", "relax", "bounce", "store", "transforms", "tree", "islands", "awake"):
            vals[field] = b[field]
    else:
        geo=sum(f[k+"_ms"] for k in ("search","broad","part_bounds","distance_cache","carry","plane","gjk","sat","clip","manifold"))
        totals=sum(b.values())
        vals.update(broad=f["broad_ms"]+f["part_bounds_ms"],geometry=geo,collide=geo-f["broad_ms"]-f["part_bounds_ms"],
                    solve=totals-geo,prepare=f["prepare_ms"],normals_friction=b["normals"]+b["friction"],motion=f["motion_ms"],warm=b["warm"],
                    total=totals,tracked_pairs=None,active_contacts=f["contacts"],rows=f["rows"],transferred=f["transferred"],sat_hits=None,
                    broad_body=f["broad_ms"],part_bounds=f["part_bounds_ms"],body_pairs=f["body_pairs"],part_pairs=f["part_pairs"],
                    normals=b["normals"],friction=b["friction"],follow=f["follow_ms"],distance_cache=f["distance_cache_ms"],plane=f["plane_ms"],
                    manifold=f["manifold_ms"],witnesses=f["witnesses"],far_gjk=f["gjk_beyond"],overlap_gjk=f["gjk_overlap"])
        vals["recheck"] = b["recheck"]
    return vals

def profstats(times, prof, modes, count, report, write):
    if report=="stages":write(("scene","selector","cut","engine","frames","field","mean","lower95","upper95","lowest_whole_run_mean"))
    elif report=="stage-ci":write(("scene","selector","cut","engine","reference","frames","field","difference","diff_lower95","diff_upper95","ratio","lower95","upper95"))
    else:write(("scene","engine","field","max_range_same_frame","frames_with_differences"))
    for s in SCENES:
        if report=="counter-check":
            for m in modes:
                for k in ("gjk_calls","sat_calls","rows","active_contacts","fresh","transferred","empty_pairs","part_pairs","sat_hits"):
                    if prof[s,m,1][0][k] is None:continue
                    values=[[prof[s,m,r][i][k] for r in range(1,count+1)] for i in range(600)]
                    span=[max(v)-min(v) for v in values]
                    write((s,m,k,max(span),sum(v!=0 for v in span)))
            continue
        for selector in modes:
            ids=top(floor(times[s,selector]))
            for cut,frames in (("top6",ids),("worst",ids[:1])):
                label=' '.join(map(str,frames)); agg={}
                for m in modes:
                    lowest={i:min(range(1,count+1),key=lambda r:prof[s,m,r][i]["total"]) for i in frames}
                    for k,v in prof[s,m,1][frames[0]].items():
                        if v is None:continue
                        values=[mean(prof[s,m,r][i][k] for i in frames) for r in range(1,count+1)]
                        agg[m,k]=values
                        if report=="stages":
                            fastest=mean(prof[s,m,lowest[i]][i][k] for i in frames)
                            write(rounded((s,selector,cut,m,label,k,*interval(values),fastest)))
                if report=="stage-ci":
                    for m in modes[:-1]:
                        for k in prof[s,m,1][0]:
                            if (m,k) not in agg or ("box",k) not in agg:continue
                            a,b=agg[m,k],agg["box",k]; d=[x-y for x,y in zip(a,b)]
                            ratio=interval([x/y for x,y in zip(a,b)]) if all(b) else (None,None,None)
                            write(rounded((s,selector,cut,m,"box",label,k,*interval(d),*ratio)))

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__);p.add_argument("source");p.add_argument("--group",default="baseline")
    p.add_argument("--modes",default="base,box");p.add_argument("--rounds",type=int,default=25);p.add_argument("--profile-rounds",type=int,default=5)
    p.add_argument("--report",choices=("summary","runs","frames","intervals","stages","stage-ci","counter-check"),default="summary")
    a=p.parse_args();modes=a.modes.split(",");src=Source(a.source); data,loads=timing(src,a.group,modes,a.rounds)
    if a.rounds%5: raise ValueError("Minimum requires complete groups of five")
    write=csv.writer(sys.stdout,lineterminator="\n").writerow
    if a.report=="intervals":ratios(data,modes,write)
    elif a.report in ("stages","stage-ci","counter-check"):profstats(data,profile(src,a.group,modes,a.profile_rounds),modes,a.profile_rounds,a.report,write)
    else:summarize(data,loads,modes,a.rounds,a.report,write)
