"""Собрать отдельные Linux-приборы для доли CCD и состояния до отсечения на одном шаге."""
import argparse
import hashlib
import json
import os
from pathlib import Path

from box3d_atom_source import one
from box3d_linux_live_search import check, flags_for


K_STATE = """
        const int selected = atomCcdOpen();
        const auto ccdState = [&]() -> AtomCcdState {
            const auto& b = world.bodies().at(size_t(selected));
            const auto q=b.orientation;
            const auto p=b.position;
            const auto v=b.linearVelocity(), w=b.angularVelocity();
            return {{p.x,p.y,p.z},{q.w,q.x,q.y,q.z},{v.x,v.y,v.z},{w.x,w.y,w.z}};
        };
"""
B_STATE = """
        const int selected = atomCcdOpen();
        const b3BodyId probeId = ids.at(size_t(selected));
        const auto ccdState = [&]() -> AtomCcdState {
            const auto p=b3Body_GetWorldCenter(probeId);
            const auto q=b3Body_GetRotation(probeId);
            const auto v=b3Body_GetLinearVelocity(probeId), w=b3Body_GetAngularVelocity(probeId);
            return {{p.x,p.y,p.z},{q.s,q.v.x,q.v.y,q.v.z},{v.x,v.y,v.z},{w.x,w.y,w.z}};
        };
"""


def harness(source, native):
    marker = '        play([&](double dt) {'
    source = one(source, marker, (B_STATE if native else K_STATE) + marker)
    arm = ('atomCcdArm(probeId.index1-1,dt,b3Body_GetMassData(probeId).mass,ccdState());' if native else
           'atomCcdArm(selected,dt,1/world.bodies().at(size_t(selected)).mass.inverseMass,ccdState());')
    source = one(source, 'atoms.before();', 'atoms.before();\n            if (atomCcdBegin()) '+arm)
    source = one(source, 'atoms.ledger.stop();', 'atoms.ledger.stop(); if (atomCcdArmed()) atomCcdEnd(ccdState());')
    return one(source, 'atoms.finish();', 'atoms.finish(); atomCcdClose();')


def kinetics(source):
    tag = '        if (fraction < 1) restrictMotion(s,float(fraction),float(dt)*narrow(gravity));'
    sample = """
        if (atomCcdSelected(int(i))) {
            const auto p = bodies[i].position + real(s.dp);
            const auto u = Quaternion{q.w,q.v.x,q.v.y,q.v.z} * bodies[i].orientation;
            atomCcdSample(fraction, {{p.x,p.y,p.z},{u.w,u.x,u.y,u.z},
                                     {s.v.x,s.v.y,s.v.z},{s.w.x,s.w.y,s.w.z}});
        }
"""
    return one(source, tag, sample+tag)


def box3d(source):
    tag = '\tif ( context.fraction < 1.0f )'
    sample = """
    if (atomCcdSelected(fastBodySim->bodyId)) {
        const b3Pos p = b3OffsetPos(base,sweep.c2);
        const b3Quat q = sweep.q2;
        const b3BodyState* speed = b3Array_Get(awakeSet->bodyStates,bodySimIndex);
        const b3Vec3 v = speed->linearVelocity, w = speed->angularVelocity;
        atomCcdSample(context.fraction, (AtomCcdState){{p.x,p.y,p.z},{q.s,q.v.x,q.v.y,q.v.z},
                                                       {v.x,v.y,v.z},{w.x,w.y,w.z}});
    }
"""
    return one(source, tag, sample+tag)


def generate(source, out, change):
    destination = out/source.name
    code = change(source.read_text())
    destination.write_text('#include "AtomCcd.h"\n'+code)
    return destination


def build(args):
    eng = Path('validation/engines').resolve()
    frame = Path('src/dynamics/box_step/Frame.cpp').resolve()
    native = Path(os.environ.get('KP_BOX_REF','research/refs/box3d')).resolve()
    out = args.out.resolve()
    out.mkdir(parents=True, exist_ok=True)
    inc = '-I'+str(eng)
    kflags = flags_for(args.kin, 'kinetica-physics', 'CXX')
    bflags = flags_for(args.box, 'box3d', 'C')
    k = generate(frame, out, kinetics)
    b = generate(native/'src/solver.c', out, box3d)
    # Frame.cpp has this per-source CMake definition on Linux x86-64; it selects the production W8 dispatch.
    check(['g++',*kflags,'-DKP_BOX_W8',inc,'-I'+str(frame.parent),'-c',k,'-o',out/'frame.o'])
    check(['gcc',*bflags,inc,'-I'+str(native/'src'),'-c',b,'-o',out/'solver.o'])
    check(['gcc','-std=gnu17','-O3','-DNDEBUG','-c',eng/'AtomCcd.c','-o',out/'probe.o'])
    sources = [k, b, frame, native/'src/solver.c', args.kin, args.box, eng/'AtomCcd.c', eng/'AtomCcd.h']
    extras = ['-DBOX3D_DOUBLE_PRECISION'] if '-DBOX3D_DOUBLE_PRECISION' in bflags else []
    for name, source, obj, libs, flags in (
            ('ours','ours.cpp','frame.o',[args.kin],[]),
            ('ours-matched','ours.cpp','frame.o',[args.kin,args.box],['-DKP_MATCH_REFERENCE_HULLS',*extras]),
            ('box','box3d.cpp','solver.o',[args.box],extras)):
        original = args.harness/'src'/source
        cpp = generate(original, out, lambda s: harness(s, name=='box'))
        check(['g++','-std=c++17','-O3','-DNDEBUG','-ffp-contract=off','-DKP_ATOM_PREPARED_COUNTS',
               *flags,inc,'-Iinclude','-I'+str(frame.parent),'-I'+str(native/'include'),cpp,
               out/obj,out/'probe.o',*libs,'-lpthread','-o',out/(name+'.next')])
        (out/(name+'.next')).replace(out/name)
        sources.extend((original,cpp,out/name))
    hashes = {str(p): hashlib.sha256(p.read_bytes()).hexdigest() for p in sources}
    (out/'images.json').write_text(json.dumps(hashes,indent=2)+'\n')


if __name__ == '__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    for entry in ('harness','kin','box','out'):
        cli.add_argument(entry, type=Path)
    build(cli.parse_args())
