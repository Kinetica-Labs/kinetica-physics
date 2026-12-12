"""Certify separation or intersection of the source vertex clouds at extreme signed-gap disagreements."""
import argparse
import hashlib
import json
from pathlib import Path
from types import SimpleNamespace

import numpy as np
from scipy.spatial import ConvexHull

from box3d_linux_witness_centre import centre,cloud


def skins(path,key):
    selected={(key[0],key[2]),(key[1],key[3])}; found={}
    with path.open() as file:
        for line in file:
            fields=line.split()
            if not fields: continue
            if fields[0]=='body': body,part=int(fields[1]),-1
            elif fields[0]=='part':
                part+=1
                if (body,part) in selected:
                    if fields[1]!='hull': raise ValueError('hull witness required')
                    found[body,part]=float(fields[fields.index('radius')+1])
    if set(found)!=selected or any(found.values()): raise ValueError('certificate requires unrounded hulls')
    return [found[key[0],key[2]],found[key[1],key[3]]]


def edges(p,hull):
    indices={tuple(sorted(edge)) for a,b,c in hull.simplices for edge in ((a,b),(b,c),(c,a))}
    return np.array([p[b]-p[a] for a,b in sorted(indices)])


def separate(points):
    hulls=[ConvexHull(p) for p in points]
    a,b=[edges(p,h) for p,h in zip(points,hulls)]
    crossed=np.cross(a[:,None,:],b[None,:,:]).reshape(-1,3)
    axes=np.vstack((hulls[0].equations[:,:3],hulls[1].equations[:,:3],crossed))
    axes=axes[np.linalg.norm(axes,axis=1)>1e-12]
    axes=axes/np.linalg.norm(axes,axis=1)[:,None]
    axes=np.vstack((axes,-axes))
    top=(points[0]@axes.T).max(axis=0)
    bottom=(points[1]@axes.T).min(axis=0)
    i=np.argmax(bottom-top)
    # Any axis gives this rigorous one-sided distance bound for the supplied vertex clouds.
    return dict(axis_world=axes[i].tolist(),maximum_A_m=float(top[i]),minimum_B_m=float(bottom[i]),
                signed_interval_mm=float(1000*(bottom[i]-top[i])))


def report(args):
    examples=json.loads(args.oracle.read_text())['examples']
    output={}
    for name,groups in examples.items():
        scene=name.rsplit('-',1)[0]
        scene_file=args.scenes/(scene+'.txt')
        state=args.inputs/(name+'.kpstate')
        for group in ('actual_empty/all','actual_empty/no_native_rows'):
            record=groups[group]; frame,*pair=record['key']
            trial=SimpleNamespace(scene=scene_file,state=state,frame=frame,key=pair)
            points=cloud(trial)
            gap=separate(points)
            result=dict(whatif_and_observed=record,scene_sha256=hashlib.sha256(scene_file.read_bytes()).hexdigest(),
                        tape_sha256=hashlib.sha256(state.read_bytes()).hexdigest(),vertices=list(map(len,points)),
                        surface_radii_m=skins(scene_file,pair))
            if gap['signed_interval_mm']>1e-5:
                result.update(source_clouds='separated',projection=gap)
            else:
                radius=centre(trial)
                result.update(source_clouds='intersect' if radius['authored_clearance_m']>1e-8 else 'unresolved',
                              interior_center_m=radius['centre_m'],inside_radius_mm=1000*radius['authored_clearance_m'],
                              max_input_vertex_outside_m=radius['max_own_vertex_outside_m'])
            output[name+'/'+group]=result
    args.output.write_text(json.dumps(output,indent=2,allow_nan=False)+'\n')


if __name__=='__main__':
    cli=argparse.ArgumentParser(description=__doc__)
    for arg in ('oracle','scenes','inputs','output'): cli.add_argument(arg,type=Path)
    report(cli.parse_args())
