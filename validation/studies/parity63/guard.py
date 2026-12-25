"""Выход за границу пола и нечисловое состояние. Отдельная сборка только для физики."""
import csv
import json
from pathlib import Path
import shutil
import subprocess
import sys
import measure as m

OBSERVE = r'''
    static FILE* guardFile = std::fopen("states.csv","w");
    if (!guardFile || st.size()!=scene.boxes.size()) std::abort();
    if (!frame) std::fprintf(guardFile,"frame,bodies,bad,side_id,side_m,bottom_id,bottom_m\n");
    double side=-1, bottom=1e100;
    int farthest=-1, lowest=-1, bad=0;
    for (size_t i=0;i<st.size();++i) {
        const auto& s=st[i];
        for (double x:{s.at.x,s.at.y,s.at.z,s.turn.w,s.turn.x,s.turn.y,s.turn.z,
                       s.v.x,s.v.y,s.v.z,s.w.x,s.w.y,s.w.z})
            if (!std::isfinite(x)) ++bad;
        if (scene.boxes[i].density==0) continue;
        const double horizontal=std::max(std::abs(s.at.x),std::abs(s.at.z));
        if (horizontal>side) side=horizontal,farthest=int(i);
        if (s.at.y<bottom) bottom=s.at.y,lowest=int(i);
    }
    std::fprintf(guardFile,"%d,%zu,%d,%d,%.17g,%d,%.17g\n",frame,st.size(),bad,farthest,side,lowest,bottom);
'''


def build():
    target=Path('p9/build/guard')
    shutil.copytree('engines',target,dirs_exist_ok=True)
    shutil.copyfile('p9/build/parity.cpp',target/'parity.cpp')
    header=target/'common.h'
    key='inline void printTrace(const SceneSpec& scene, int frame, const std::vector<State>& st) {'
    src=header.read_text()
    assert src.count(key)==1
    header.write_text(src.replace(key,key+OBSERVE))
    flags=['g++','-O3','-DNDEBUG','-std=c++17','-ffp-contract=off','-I'+str(target)]
    subprocess.run(flags+['-Ip9/include','-DKP_EQUAL_MODE','-DKP_EQUAL_PRIVATE',target/'parity.cpp',
                          'bin/P9.a','-lpthread','-o','bin/guard-P9'],check=True)
    subprocess.run(flags+['-I../research/refs/box3d/include',target/'box3d.cpp',
                          '../build/box3d/src/libbox3d.a','-lpthread','-o','bin/guard-B'],check=True)


def ground(file):
    lines=Path(file).read_text().splitlines()
    assert list(map(float,lines[0].split()[3:6]))==[0,-0.5,0]
    assert list(map(float,lines[0].split()[7:11]))==[1,0,0,0]
    assert list(map(float,lines[10].split()[1:]))==[0,0,0,1,0,0,0]
    corners=[list(map(float,s.split())) for s in lines[2:10]]
    half=abs(corners[0][0])
    assert all([abs(x),abs(y),abs(z)]==[half,0.5,half] for x,y,z in corners)
    return half


def run(engine,n,scene):
    path=Path('raw/guard')/str(n)/scene/engine
    if (path/'result.json').exists():
        return
    path.mkdir(parents=True,exist_ok=True)
    spec=m.inputs(engine,scene,n,path,False)
    ref=Path('raw/quality')/engine/str(n)/scene
    env=spec['env']
    half=ground(env['EDITOR_SCENE'])
    env.pop('COUNTS_OUT')
    env.pop('POSES_OUT',None)
    for k in ['EDITOR_SCENE','KP_TOLERANCES']:
        if k in env:
            env[k]=str(Path(env[k]).resolve())
    exe=Path('bin/guard-'+engine).resolve()
    with (path/'log').open('w') as out:
        subprocess.run([exe]+spec['cmd'][1:],env=env,cwd=path,stdout=out,check=True,timeout=1800)
    def trace(d):
        return [r for r in (d/'log').read_bytes().splitlines() if r.startswith(b'{"frame":')]
    rows=list(csv.DictReader((path/'states.csv').open()))
    assert trace(path)==trace(ref) and len(rows)==len(trace(ref))==int(env['FRAMES'])
    assert [int(r['frame']) for r in rows]==list(range(len(rows)))
    result=dict(half=half,exe=m.sha(exe),csv=m.sha(path/'states.csv'),trace=m.sha(path/'log'))
    (path/'result.json').write_text(json.dumps(result))
    print(n,scene,engine,len(rows),flush=True)


def summarize(root):
    print('\n### Проверка каждого тела после шага\n')
    print('| Подшагов | Сцена | Первый выход за край M / B | Первый провал M / B |')
    print('|---:|---|---|---|')
    frames=states=bad=0
    for n in (32,4):
        for s in m.WINDOW+m.STACKS:
            hits=[]
            for e in ('P9','B'):
                path=root/'guard'/str(n)/s/e
                meta=json.loads((path/'result.json').read_text())
                assert m.sha(path/'states.csv')==meta['csv'] and m.sha(path/'log')==meta['trace']
                rows=list(csv.DictReader((path/'states.csv').open()))
                frames+=len(rows)
                states+=sum(int(r['bodies']) for r in rows)
                bad+=sum(int(r['bad']) for r in rows)
                side=next((r['frame']+' ('+r['side_id']+')' for r in rows if float(r['side_m'])>meta['half']),'—')
                below=next((r['frame']+' ('+r['bottom_id']+')' for r in rows if float(r['bottom_m'])<-1),'—')
                hits.append([side,below])
            if any(x!='—' for hit in hits for x in hit):
                print(f'| {n} | {s} | '+' | '.join(' / '.join(z) for z in zip(*hits))+' |')
    print(f'\nПроверено {frames} кадров и {states} состояний тел, по 13 компонент. Нечисловых значений {bad}.')


if __name__=='__main__':
    if len(sys.argv)==2:
        summarize(Path(sys.argv[1]))
    else:
        build()
        for n in (32,4):
            for scene in m.WINDOW+m.STACKS:
                for engine in ('P9','B'):
                    run(engine,n,scene)
