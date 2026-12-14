"""По исходным строкам стадий, контроль пар и длительностей. Вложения не суммируются повторно."""
import csv
import json
from statistics import median
from series import m, detail, plan
from summary import interval, write_csv


def load():
    data = {}
    for k in plan():
        parent=m.ROOT.joinpath(*map(str,k))
        work=parent/(parent/'ok').read_text().strip()
        r=json.loads((work/'run.json').read_text())
        assert tuple(r['key'])==k and not r['resumed']
        args,env,count=m.settings(k[0],k[-1],k[1],work)
        assert (args,env,count)==(r['argv'],r['env'],r['frames'])
        cpus=r['cpus']
        assert len(set(cpus))==len(cpus)==k[1] and set(cpus)<=set(range(12))
        assert k[1]!=1 or cpus==[7]
        assert max(r['background'][c+d] for c in cpus for d in (0,12))<=25
        times=m.values(work,k[0],k[-1],count)
        assert (times[count//2],times[count*99//100],times[-1])==(r['p50'],r['p99'],r['maximum'])
        data[k]=r
    order=sorted((r['start'],r['end']) for r in data.values())
    assert all(a[1]<=b[0] for a,b in zip(order,order[1:]))
    for (s,n,i,e), row in data.items():
        if e!='B':
            assert (row['start']<data[s,n,i,'B']['start'])==bool(i%2)
    print('Проверено запусков',len(data))
    return data


def times(r):
    path=m.Path(r['path'])
    s,n,i,e=r['key']
    b=e=='B'
    rows=([line[8:] for line in (path/'log').read_text().splitlines() if line.startswith('PROFILE,')]
          if b else (path/'phases.csv').read_text().splitlines())
    rows=list(csv.DictReader(rows))
    frames=r['frames']
    assert len(rows)==frames*(8 if s in m.STRESS else 1)
    def total(col):
        return sum(float(j[col]) for j in rows)
    if b:
        denom=total('sat')
        return dict(frame=total('step')/frames, pairs=total('pairs')/frames, collide=total('collide')/frames,
                    solve=total('solve')/frames,setup=total('solverSetup')/frames,prepare=total('prepareConstraints')/frames,
                    velocities=total('integrateVelocities')/frames, warm=total('warmStart')/frames,
                    push=total('solveImpulses')/frames,positions=total('integratePositions')/frames,
                    relax=total('relaxImpulses')/frames,bounce=total('restitution')/frames,
                    store=total('storeImpulses')/frames,finalize=total('transforms')/frames,
                    continuous=total('continuous')/frames, hits=total('hits'),sat=denom,
                    percent=100*total('hits')/denom if denom else 0)
    result={k:total(k)/1e6/frames for k in rows[0] if k!='step'}
    result['frame']=sum(result.values())-result['continuous']
    result['solve']=result['frame']-sum(result[k] for k in ('world','pairs','collide'))
    return result


def stages(data):
    values={k:times(v) for k,v in data.items()}
    profiles,counts=[],[]
    for s,n,i,e in plan():
        if i!=1 or e!='P':
            continue
        def group(engine,name):
            return median(values[s,n,j,engine][name] for j in range(1,4))
        counts.append((s,n,*[group('B',k) for k in ('hits','sat','percent')]))
        for key in values[s,n,1,'B']:
            if key not in values[s,n,1,'P']:
                continue
            a,b=group('P',key),group('B',key)
            profiles.append((s,n,key,a,b,a-b,a/b if b else ''))
    write_csv('stages.csv','scene n stage m_ms b_ms delta_ms ratio',profiles)
    write_csv('cache.csv','scene n hits sat percent',counts)


def summary(rows):
    output=[]
    for s,n,i,e in plan():
        if e!='M' or i!=1:
            continue
        def runs(engine):
            return [rows[s,n,j,engine] for j in range(1,6)]
        def group(a):
            return [median(r['p50'] for r in a),median(r['p99'] for r in a),max(r['maximum'] for r in a),
                    median(100*r['cpu_s']/r['wall_s']/24 for r in a)]
        left,right=runs('M'),runs('B')
        a,b=group(left),group(right)
        ratios=[x['p50']/y['p50'] for x,y in zip(left,right)]
        clear=sum(max(x['sibling'],y['sibling'])<=25 for x,y in zip(left,right))
        output.append((s,n,*a,*b,a[0]/b[0],*interval(ratios),clear))
    write_csv('comparison.csv','scene n m50 m99 mmax cpu_m b50 b99 bmax cpu_b ratio paired low high clean',output)


if __name__=='__main__':
    assert (m.ROOT/'done').exists()
    (stages if detail else summary)(load())
