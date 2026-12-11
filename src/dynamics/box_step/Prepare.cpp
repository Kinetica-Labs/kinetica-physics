#include "Recycle.h"
#include <algorithm>

namespace kp::boxstep {
namespace {
using Four = std::array<int,4>;

Symmetric<float> sym(const Matrix3x3& m) {
    return {float(m.rows[0].x),float(m.rows[0].y),float(m.rows[0].z),
            float(m.rows[1].y),float(m.rows[1].z),float(m.rows[2].z)};
}

// Сжатие выпуклой площадки: глубочайшая, дальняя, наибольший треугольник и крайняя от его сторон.
Four vertices(const ContactManifold& m) {
    Four ids{0,1,2,3};
    if (m.count <= 4) return ids;
    for (int i=1; i<m.count; ++i) if (m.points[i].separation < m.points[ids[0]].separation) ids[0]=i;
    const Vector3 origin=m.points[ids[0]].onA;
    for (int k=1; k<4; ++k) {
        Real best=-1;
        for (int i=0; i<m.count; ++i) {
            if (std::find(ids.begin(),ids.begin()+k,i)!=ids.begin()+k) continue;
            const Vector3 d=m.points[i].onA-origin;
            Real score=d.dot(d);
            if (k==2) score=abs(d.cross(m.points[ids[1]].onA-origin).dot(m.normal));
            if (k==3) {
                score=0;
                for (int j=0; j<3; ++j) {
                    const Vector3 edge=m.points[ids[(j+1)%3]].onA-m.points[ids[j]].onA;
                    const Real area=edge.cross(m.points[i].onA-m.points[ids[j]].onA).dot(m.normal);
                    const Real inside=edge.cross(m.points[ids[(j+2)%3]].onA-m.points[ids[j]].onA).dot(m.normal);
                    score+=std::max(Real(0), inside<0 ? area : -area);
                }
            }
            if (score>best) best=score, ids[k]=i;
        }
    }
    return ids;
}

void softness(Patch<float>& p, const Step& step, bool fixed) {
    const float hz=std::min(step.contactHz,0.125f*step.invH)*(fixed ? 2.0f : 1.0f);
    const float omega=2.0f*float(kPi)*hz, z=step.damping*(fixed ? 0.5f : 1.0f);
    const float a=2.0f*z+step.h*omega, b=step.h*omega*a;
    p.impulseScale=hz>0 ? 1.0f/(1.0f+b) : 0.0f;
    p.massScale=b*p.impulseScale;
    p.bias=a>0 ? p.massScale*omega/a : 0.0f;
}

Point<float> preparePoint(const ContactPoint& geom, const Patch<float>& p, F3 anchorA, F3 anchorB,
                          const FState& sa, const FState& sb) {
    Point<float> v;
    v.a=anchorA, v.b=anchorB;
    const auto armA=v.a.cross(p.normal), armB=v.b.cross(p.normal);
    v.mass=reciprocal(p.ma+p.mb+armA.dot(p.ia.apply(armA))+armB.dot(p.ib.apply(armB)));
    v.separation=float(geom.separation)-(v.b-v.a).dot(p.normal);
    v.approach=((sb.v+sb.w.cross(v.b))-(sa.v+sa.w.cross(v.a))).dot(p.normal);
    return v;
}

void frictionMass(Patch<float>& p) {
    const F3 a1=p.centerA.cross(p.t1), a2=p.centerA.cross(p.t2);
    const F3 b1=p.centerB.cross(p.t1), b2=p.centerB.cross(p.t2);
    const float xx=p.ma+p.mb+a1.dot(p.ia.apply(a1))+b1.dot(p.ib.apply(b1));
    const float yy=p.ma+p.mb+a2.dot(p.ia.apply(a2))+b2.dot(p.ib.apply(b2));
    const float xy=a1.dot(p.ia.apply(a2))+b1.dot(p.ib.apply(b2));
    const float inverse=reciprocal(xx*yy-xy*xy);
    p.tanXX=inverse*yy, p.tanXY=-inverse*xy, p.tanYY=inverse*xx;
    p.twistMass=reciprocal(p.normal.dot(p.ia.apply(p.normal)+p.ib.apply(p.normal)));
    if (p.rolling>0) {
        const F3 x=p.ia.apply({1,0,0})+p.ib.apply({1,0,0}), y=p.ia.apply({0,1,0})+p.ib.apply({0,1,0});
        const F3 z=p.ia.apply({0,0,1})+p.ib.apply({0,0,1});
        const auto inertia=Matrix3x3::fromColumns(real(x),real(y),real(z));
        if (inertia.determinant()>0) p.rollingMass=sym(inertia.inverse());
    }
}

void takePoints(Constraint& c, BoxContactMemory& next, const BoxContactMemory& last, const ContactPair& pair,
                const std::vector<Body>& bodies, const StepArray<FState>& states, float warm) {
    auto& p=c.patch;
    const auto ids=vertices(pair.manifold);
    c.count=next.count=std::min(4,pair.manifold.count);
    if (pair.recycledIndex>=0) next.anchors=last.anchors;
    else RecycledContacts::remember(next.anchors,bodies[c.a],bodies[c.b],pair);
    float weights=0;
    for (int i=0; i<c.count; ++i) {
        const auto& g=pair.manifold.points[ids[i]];
        auto& v=p.points[i];
        if (pair.recycledIndex<0) {
            const Vector3 at=0.5*(g.onA+g.onB);
            next.anchors.a[i]=at-bodies[c.a].position;
            next.anchors.b[i]=at-bodies[c.b].position;
            next.anchors.gap[i]=float(g.separation);
        }
        v=preparePoint(g,p,narrow(next.anchors.a[i]),narrow(next.anchors.b[i]),states[c.a],states[c.b]);
        next.features[i]=g.id;
        for (int j=0; j<last.count; ++j) if (g.id==last.features[j]) { c.load.normal[i]=warm*last.normal[j]; break; }
        const float w=std::clamp(2.0f-float(g.separation)/0.02f,1e-10f,1.0f);
        p.centerA=p.centerA+w*v.a, p.centerB=p.centerB+w*v.b, weights+=w;
    }
    p.centerA=reciprocal(weights)*p.centerA, p.centerB=reciprocal(weights)*p.centerB;
    for (int i=0; i<c.count; ++i) p.points[i].lever=length(p.points[i].a-p.centerA);
}

void materials(Constraint& c, const ContactPair& pair, const std::vector<Body>& bodies, const StepArray<BodyData>& data,
               const Step& step) {
    Patch<float>& p=c.patch;
    c.a=pair.a, c.b=pair.b;
    const auto& a=data[c.a]; const auto& b=data[c.b];
    p.ia=a.inertia, p.ib=b.inertia, p.ma=a.invMass, p.mb=b.invMass;
    p.normal=narrow(pair.manifold.normal);
    const F3 n=p.normal;
    p.t1=unit((n.x< -0.5f || n.x>0.5f) ? F3{n.y,-n.x,0} : F3{0,n.z,-n.y});
    p.t2=p.t1.cross(n);
    p.friction=rootOf(float(bodies[c.a].friction)*float(bodies[c.b].friction));
    p.restitution=float(std::max(bodies[c.a].restitution,bodies[c.b].restitution));
    p.rolling=step.rolling;
    softness(p,step,!a.moving || !b.moving);
}

// Старые цвета занимают места до добавления новых пар. У статической опоры запись скорости отсутствует.
void color(PairList& list, const StepArray<BodyData>& bodies, std::vector<BoxContactMemory>& cache) {
    StepArray<unsigned> used(bodies.size(),0);
    for (int pass=0; pass<2; ++pass) {
        for (size_t i=0; i<list.contacts.size(); ++i) {
            const auto& c=list.contacts[i];
            int& col=cache[c.cache].color;
            if ((pass==0)!=(col>=0)) continue;
            const bool a=bodies[c.a].dynamic, b=bodies[c.b].dynamic;
            const unsigned taken=(a ? used[c.a] : 0u)|(b ? used[c.b] : 0u);
            if (pass==0 && col<23 && (taken & (1u<<col))) { col=-1; continue; }
            if (pass==1) {
                col=23;
                if (a && b) { for (int j=0; j<20; ++j) if (!(taken&(1u<<j))) {col=j; break;} }
                else { for (int j=22; j>=1; --j) if (!(taken&(1u<<j))) {col=j; break;} }
            }
            if (a) used[c.a]|=1u<<col;
            if (b) used[c.b]|=1u<<col;
        }
    }
    for (size_t i=0;i<list.contacts.size();++i) list.colors[cache[list.contacts[i].cache].color].push_back(int(i));
}
} // namespace

void prepare(PairList& out, const std::vector<ContactPair>& pairs, const std::vector<Body>& bodies,
             const StepArray<BodyData>& data, const StepArray<FState>& states, std::vector<BoxContactMemory>& cache, std::vector<BoxContactMemory>& next,
             const Step& step, float warmScale) {
    next.clear();
    next.reserve(pairs.size()), out.contacts.reserve(pairs.size());
    size_t cursor=0;
    for (const auto& pair:pairs) {
        if (!pair.manifold.count) continue;
        const PairFinder::Key key{pair.a,pair.b,pair.partA,pair.partB};
        while (cursor<cache.size() && cache[cursor].key<key) ++cursor;
        static const BoxContactMemory empty{};
        const bool cached=cursor<cache.size() && cache[cursor].key==key &&
            (pair.recycledIndex>=0 || RecycledContacts::sameShapes(cache[cursor].anchors,bodies[pair.a],bodies[pair.b],key));
        const auto& last=cached ? cache[cursor] : empty;
        auto& entry=next.emplace_back(); entry.key=key, entry.color=last.color;
        auto& c=out.contacts.emplace_back(); c.cache=int(next.size()-1);
        materials(c,pair,bodies,data,step);
        takePoints(c,entry,last,pair,bodies,states,warmScale);
        frictionMass(c.patch);
        c.load.tangent1=warmScale*c.patch.t1.dot(narrow(last.tangent));
        c.load.tangent2=warmScale*c.patch.t2.dot(narrow(last.tangent));
        c.load.twist=warmScale*last.twist, c.load.rolling=warmScale*narrow(last.rolling);
        for (int i=0; i<c.count; ++i) out.bounce |= c.patch.restitution>0 && c.patch.points[i].approach < -step.bounceSpeed;
    }
    cache.swap(next);
    color(out,data,cache);
}

void store(const PairList& list, std::vector<BoxContactMemory>& cache) {
    for (const auto& c:list.contacts) {
        auto& entry=cache[c.cache];
        entry.normal=c.load.normal;
        entry.tangent=real(c.load.tangent1*c.patch.t1+c.load.tangent2*c.patch.t2);
        entry.rolling=real(c.load.rolling), entry.twist=c.load.twist;
    }
}
} // namespace kp::boxstep
