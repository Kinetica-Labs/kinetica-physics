"""Цена этапов в диагностических запусках. Совпадающие по времени участки не складываются."""
import csv
import sys
from pathlib import Path
from statistics import mean


def stats(roots):
    rows = []
    search = []
    for root in roots:
        with (root/'detail.csv').open() as stream:
            values = [{k:int(v) for k,v in row.items()} for row in csv.DictReader(stream)]
        assert len(values)==600
        rows.extend(values)
        with (root/'stages.csv').open() as stream:
            search.extend(float(row['search']) for row in csv.DictReader(stream))
    result = {k:mean(row[k] for row in rows) for k in ('clock_ns','calls','hits','separated','fresh')}
    result.update(n=len(roots),search=mean(search))
    for name in ('tree','faces','edges','clip','reduce','check','contact'):
        raw = mean(r[name+'_ns'] for r in rows)
        cost = mean(r['clock_ns']*r[name+'_n'] for r in rows)
        if name=='clip' and roots[0].name=='B':
            raw -= mean(r['reduce_ns']+r['clock_ns']*r['reduce_n'] for r in rows)
        result[name] = (raw-cost)*1e-6
        result[name+'_n'] = mean(r[name+'_n'] for r in rows)
    return result


if __name__=='__main__':
    for group,m in [('fine','P1'),('fine9','P9')]:
        for scene in ('heap-64','stack-pyr385-j'):
            base=Path(sys.argv[1])/group/scene
            reps=[d for d in sorted(base.glob('[1-5]')) if all((d/e/'done.json').exists() for e in ('B',m))]
            for e in ('B',m):
                if reps:
                    out=stats([d/e for d in reps])
                    print(group,scene,e,' '.join(k+'='+str(round(v,5)) for k,v in out.items()))
