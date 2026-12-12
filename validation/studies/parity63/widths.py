"""Отдельная проверка ширины и запасной вершины. Использует снимок P1, без часов."""
import json
from pathlib import Path
import subprocess
import instrument as lab
import measure
from replay import capture_only


def build():
    dest=Path('build/widths')
    dest.mkdir(exist_ok=True)
    lab.OUT=dest
    src=Path('src/collision')
    pair=lab.copy(src/'ContactPair.cpp',[
        ('if (againstPlane<false>(a,b,reach-kContactDistance,band,0,separated,plane)) return plane;',
         '''if (againstPlane<false>(a,b,reach,band,0,separated,plane)) return plane;
    band += kContactDistance;''')])
    flags=lab.CPP+['-Iinclude','-DKP_EQUAL_PRIVATE','-DKP_EQUAL_MODE']
    def compile_one(path):
        subprocess.run(flags+['-c',str(path),'-o',str(path)+'.o'],check=True)
        return str(path)+'.o'
    objects=[compile_one(s) for s in [pair,'build/parity.cpp','validation/studies/parity63/Witness.cpp']]
    for key,limit in [('P7D','Real(-0.005)'),('P7A','-sat::axisRoundoff(a.view,b.view)'),('P7N','-std::numeric_limits<Real>::infinity()')]:
        hull=lab.copy(src/'narrowphase/HullVsHullAlgorithm.cpp',[
            ('axis.separation < -sat::axisRoundoff(a.view,b.view)','axis.separation < '+limit)])
        obj=compile_one(hull)
        for prefix,main in [('',objects[1]),('witness-',objects[2])]:
            subprocess.run(flags+[main,objects[0],obj,'bin/P1.a','-lpthread','-o','bin/'+prefix+key],check=True)
        with Path('raw/witness-'+key+'.csv').open('w') as file:
            result=subprocess.run(['bin/witness-'+key],stdout=file)
        if result.returncode != (2 if key=='P7N' else 0):
            raise RuntimeError('Неожиданный ответ на тройке пар '+key)
        yield key


def run(engine, scene, steps=32):
    path=measure.ROOT/'quality'/engine/str(steps)/scene
    path.mkdir(parents=True,exist_ok=True)
    spec=measure.inputs(engine,scene,steps,path,False)
    meta=capture_only(spec['cmd'],spec['env'],path)
    with (path/'log').open('rb') as lock:
        meta.update(measure.inspect(path,spec['env'],lock))
    meta.update(inputs=spec,files={f.name:measure.sha(f) for f in path.iterdir() if f.name!='done.json'})
    (path/'done.json').write_text(json.dumps(meta,allow_nan=False))
    print(engine,steps,scene,meta.get('peak'),meta.get('mean'),meta['files'].get('poses'),flush=True)


if __name__=='__main__':
    measure.CPU=10
    for e in build():
        for s in ['heap-27','heap-64','heap-8','editor-scene']:
            run(e,s)
