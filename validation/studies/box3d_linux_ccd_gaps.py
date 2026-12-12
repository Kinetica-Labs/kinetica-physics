"""Зазор от фактических ядер до верхней плоскости пола по линейному движению ЦМ и nlerp."""
import argparse
import csv
import math
import struct
from pathlib import Path

from box3d_linux_ccd_capture import decode, normalized, save, tape
from box3d_linux_run import SCENES, sha

ENGINES = ('ours', 'ours-matched', 'box')


def cross(a,b):
    return (a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0])


def rotate(q, p):
    qv=q[1:]
    u=cross(qv,p)
    v=cross(qv,u)
    return tuple(a+2*(q[0]*b+c) for a,b,c in zip(p,u,v))


def add(a,b):
    return tuple(x+y for x,y in zip(a,b))


def subtract(a,b):
    return tuple(x-y for x,y in zip(a,b))


def dot(a,b):
    return sum(x*y for x,y in zip(a,b))


def cloud(path):
    result = {}
    with path.open(newline='') as stream:
        for r in csv.DictReader(stream):
            k=(r['engine'],int(r['body']))
            point=tuple(float(r[i+'_m']) for i in 'xyz')
            result.setdefault(k,[]).append((int(r['part']),int(r['vertex']),float(r['radius_m']),point))
    return result


def before(path, frame, body):
    n,frames,stride,data=tape(path)
    if not (0<=frame<frames and 0<=body<n) or struct.unpack_from('<I',data,frame*stride)[0]!=frame:
        raise ValueError('unexpected tape marker or requested body')
    row=struct.unpack_from('<7f',data,frame*stride+4+52*body)
    return row[:3],normalized(row[3:])


def floor_rect(points, pose):
    p,q=pose
    surface=[(r,add(p,rotate(q,v))) for _,_,r,v in points]
    height=max(w[1]+r for r,w in surface)
    top=[(w[0],w[2]) for r,w in surface if abs(w[1]+r-height)<1e-7]
    bounds=tuple((min(a),max(a)) for a in zip(*top))
    if len(bounds)!=2 or any(lo>=hi for lo,hi in bounds):
        raise ValueError('degenerate horizontal upper face')
    for x in bounds[0]:
        for z in bounds[1]:
            if min(math.dist((x,z),p) for p in top)>1e-6:
                raise ValueError('plane witness requires a horizontal rectangular upper face')
    return height, bounds


class Sweep:
    def __init__(self, states, author, parts, floor):
        initial,uncut=states
        self.center=initial['center']
        self.motion=subtract(uncut['center'],self.center)
        self.q0=normalized(initial['rotation'])
        q1=normalized(uncut['rotation'])
        if dot(self.q0,q1)<0:
            q1=tuple(-a for a in q1)
        self.dq=subtract(q1,self.q0)
        unrotate=(self.q0[0],*(-x for x in self.q0[1:]))
        origin,qbody=author
        offset=subtract(origin,self.center)
        self.points=[(k,i,r,rotate(unrotate,add(offset,rotate(qbody,p)))) for k,i,r,p in parts]
        self.floor,self.bounds=floor
        reach=max(math.hypot(*p)+r for _,_,r,p in self.points)
        for c in (self.center,uncut['center']):
            for v,(lo,hi) in zip((c[0],c[2]),self.bounds):
                if v-reach<lo or v+reach>hi:
                    raise ValueError('body leaves the finite floor footprint')

    def gap(self, t):
        mix=add(self.q0,[t*d for d in self.dq])
        q=tuple(v/math.hypot(*mix) for v in mix)
        c=add(self.center,[t*d for d in self.motion])
        cores=((k,i,r,add(c,rotate(q,p))) for k,i,r,p in self.points)
        gap,part,idx,radius,world=min((p[1]-r-self.floor,k,i,r,p) for k,i,r,p in cores)
        return dict(fraction=t, gap_mm=1000*gap, part=part, vertex=idx, radius_m=radius, world_core_m=world)

    def roots(self, target):
        d0,d1,d2=dot(self.q0,self.q0),2*dot(self.q0,self.dq),dot(self.dq,self.dq)
        dy=self.motion[1]
        q1=add(self.q0,self.dq)
        hits=[]
        for k,i,r,p in self.points:
            a=self.center[1]-self.floor-r-target
            y0,y2=quat_height(self.q0,p),quat_height(self.dq,p)
            y1=quat_height(q1,p)-y0-y2
            t=first_root((a*d0+y0,dy*d0+a*d1+y1,dy*d1+a*d2+y2,dy*d2))
            if t is not None:
                hits.append((t,k,i))
        if not hits:
            return None
        t,k,i=min(hits)
        size=self.gap(t)['gap_mm']
        if t>0 and abs(size-1000*target)>1e-7:
            raise ValueError('cubic crossing differs from independently rotated vertex minimum')
        return dict(fraction=t,part=k,vertex=i,gap_mm=size)


def quat_height(q,p):
    # y от q p q* до деления на |q|², квадратичен по компонентам q.
    w,x,y,z=q
    return 2*(x*y+w*z)*p[0]+(w*w-x*x+y*y-z*z)*p[1]+2*(y*z-w*x)*p[2]


def first_root(c):
    # Нули производной кубического уравнения делят [0,1] на монотонные отрезки.
    val=lambda t: c[0]+t*(c[1]+t*(c[2]+t*c[3]))
    x,y,z=3*c[3],2*c[2],c[1]
    cut=[]
    if x!=0:
        discriminant=y*y-4*x*z
        if discriminant>=0:
            v=-0.5*(y+math.copysign(math.sqrt(discriminant),y))
            cut=[v/x,z/v] if v!=0 else [0]
    elif y!=0:
        cut=[-z/y]
    marks=[0,*sorted(set(v for v in cut if 0<v<1)),1]
    for lo,hi in zip(marks,marks[1:]):
        if val(lo)<=0:
            return lo
        if val(hi)>0:
            continue
        for _ in range(55):
            mid=(lo+hi)/2
            if val(mid)>0: lo=mid
            else: hi=mid
        return hi
    return None


def scene_result(args, scene):
    catalog=args.vertices/f'vertices-{scene}.csv'
    pts=cloud(catalog)
    cuts, paths={},{}
    for e in ENGINES:
        stem=args.directory/f'ccd-{scene}-{e}'
        path=stem.with_suffix('.csv')
        with path.open(newline='') as s:
            states={r['phase']:r for r in csv.DictReader(s)}
        if 'uncut' not in states or int(states['before']['frame'])!=args.step:
            raise ValueError(f'{path}: missing selected sweep')
        body=int(states['before']['body'])
        cuts[e]=float(states['uncut']['fraction'])
        binary=stem.with_suffix('.kpstate')
        plane=floor_rect(pts[e,0],before(binary,args.step,0))
        paths[e]=Sweep([decode(states[k]) for k in ('before','uncut')],before(binary,args.step,body),pts[e,body],plane)
    output={}
    for e,sweep in paths.items():
        output[e]=dict(floor_y_m=sweep.floor, radius_values_m=sorted({r for _,_,r,_ in sweep.points}),
                       vertices=len(sweep.points), initial=sweep.gap(0), free_end=sweep.gap(1),
                       at_measured_cut={name:sweep.gap(t) for name,t in cuts.items()},
                       first_reaching_mm={str(g):sweep.roots(g/1000) for g in (3.75,5.0,6.25)})
    return dict(vertex_sha256=sha(catalog),programs=output)


if __name__=='__main__':
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('directory',type=Path)
    cli.add_argument('--vertices',type=Path)
    cli.add_argument('--step',type=int,default=18)
    cli.add_argument('--output',type=Path)
    args=cli.parse_args()
    args.vertices=args.vertices or args.directory
    result={s:scene_result(args,s) for s in SCENES}
    save(args.output or args.directory/'ccd-gaps.json',result)
