"""Парная проверка после завершения проверок на соседних физических ядрах."""
import json
from statistics import median

from summary import compare, write_csv
from measure import ROOT, settings, values


def check_order(runs):
    for scene in ('rain1000', 'heap-64'):
        for n in (1, 8, 12):
            engines = (['M0'] if n == 1 else []) + ['previous', 'M', 'B']
            for cycle in range(1, 6):
                order = engines if cycle%2 else engines[::-1]
                rows = [runs[scene,n,e][cycle] for e in order]
                assert all(a['end'] <= b['start'] for a,b in zip(rows,rows[1:]))


def read():
    records = {}
    for ok in ROOT.glob('*/*/*/*/ok'):
        path = ok.parent / ok.read_text().strip()
        record = json.loads((path/'run.json').read_text())
        scene, n, i, engine = record['key']
        args, env, count = settings(scene, engine, n, path)
        assert record['argv'] == args and record['env'] == env and not record['checking']
        rows = values(path, scene, engine, count)
        assert (record['p50'], record['p99'], record['maximum']) == (rows[count//2], rows[count*99//100], rows[-1])
        records.setdefault((scene,n,engine), {})[i] = record
    return records


def main():
    assert (ROOT/'done').exists()
    runs = read()
    assert len(runs) == 20
    check_order(runs)
    detail, pairs = [], []
    for key, group in sorted(runs.items()):
        assert set(group) == {1, 2, 3, 4, 5}
        scene, n, engine = key
        rows = list(group.values())
        detail.append((*key, median(r['p50'] for r in rows), median(r['p99'] for r in rows),
                       max(r['maximum'] for r in rows), median(r['cpu_s']/r['wall_s'] for r in rows),
                       sum(r['sibling'] <= 25 for r in rows)))
        if engine != 'M':
            continue
        for other in ('M0','previous','B'):
            if (scene,n,other) in runs:
                pairs.extend(compare(runs,key,(scene,n,other)))
        if n > 1:
            pairs.extend(compare(runs,(scene,1,'M'),key))
    write_csv('groups.csv','scene n engine median_ms p99_ms max_ms cpu_per_wall clean',detail)
    write_csv('ratios.csv','scene n engine base_n base_engine metric rounds ratio lo95 hi95 faster clean clean_median',pairs)
    print('Контроль',sum(map(len,runs.values())))


if __name__ == '__main__':
    main()
