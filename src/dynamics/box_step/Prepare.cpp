#include "Recycle.h"
#include "ReducePatch.h"
#include <algorithm>

namespace kp::boxstep {
namespace {
Symmetric<float> sym(const Matrix3x3& m) {
    return {float(m.rows[0].x),float(m.rows[0].y),float(m.rows[0].z),
            float(m.rows[1].y),float(m.rows[1].z),float(m.rows[2].z)};
}

struct ContactSoftness { float bias, massScale, impulseScale; };

ContactSoftness softness(const Step& step, bool fixed) {
    const float hz=std::min(step.contactHz,0.125f*step.invH)*(fixed ? 2.0f : 1.0f);
    const float omega=2.0f*float(kPi)*hz, z=step.damping*(fixed ? 0.5f : 1.0f);
    const float a=2.0f*z+step.h*omega, b=step.h*omega*a;
    const float impulseScale=hz>0 ? 1.0f/(1.0f+b) : 0.0f;
    const float massScale=b*impulseScale;
    return {a>0 ? massScale*omega/a : 0.0f,massScale,impulseScale};
}

void prepareRolling(PatchMaterial<float>& p, const Symmetric<float>& ia, const Symmetric<float>& ib) {
    const F3 x=ia.apply({1,0,0})+ib.apply({1,0,0}), y=ia.apply({0,1,0})+ib.apply({0,1,0});
    const F3 z=ia.apply({0,0,1})+ib.apply({0,0,1});
    const auto inertia=Matrix3x3::fromColumns(real(x),real(y),real(z));
    if (inertia.determinant()>0) p.rollingMass=sym(inertia.inverse());
}

void preparePoint(Constraint& c, int i, const BoxContactMemory& next, const BoxContactMemory& last,
                  const StepArray<FState>& states, float warm) {
    if (c.patch.restitution>0) {
        const auto& a=states[c.a]; const auto& b=states[c.b];
        const auto ra=narrow(next.anchors.a[i]), rb=narrow(next.anchors.b[i]);
        c.approach[i]=((b.v+b.w.cross(rb))-(a.v+a.w.cross(ra))).dot(c.patch.normal);
    }
    for (int j=0; j<last.count; ++j) if (next.features[i]==last.features[j]) {
        c.load.normal[i]=warm*last.normal[j];
        break;
    }
}

void takePoints(Constraint& c, BoxContactMemory& next, const BoxContactMemory& last, const ContactPair& pair,
                const std::vector<Body>& bodies, const StepArray<FState>& states, const BoxContactGaps& gaps, float warm) {
    c.anchors=&next.anchors;
    if (pair.recycledIndex>=0) {
        c.count=next.count=last.count;
        if (&next!=&last) { next.anchors=last.anchors; next.features=last.features; }
        c.gaps=&gaps.at(size_t(pair.recycledIndex));
        for (int i=0; i<c.count; ++i) preparePoint(c,i,next,last,states,warm);
        return;
    }
    const auto selected=vertices(pair,bodies);
    c.count=next.count=selected.count;
    RecycledContacts::remember(next.anchors,bodies[c.a],bodies[c.b],pair);
    for (int i=0; i<c.count; ++i) {
        const auto& g=pair.manifold.points[selected.ids[i]];
        const Vector3 at=0.5*(g.onA+g.onB);
        next.anchors.a[i]=at-bodies[c.a].position, next.anchors.b[i]=at-bodies[c.b].position;
        next.anchors.gap[i]=float(g.separation);
        next.features[i]=g.id;
        preparePoint(c,i,next,last,states,warm);
    }
}

void materials(Constraint& c, const ContactPair& pair, const std::vector<Body>& bodies, const StepArray<BodyData>& data,
               const Step& step, const std::array<ContactSoftness,2>& coefficients) {
    auto& p=c.patch;
    c.a=pair.a, c.b=pair.b;
    const auto& a=data[c.a]; const auto& b=data[c.b];
    p.normal=narrow(pair.manifold.normal);
    const F3 n=p.normal;
    p.t1=unit((n.x< -0.5f || n.x>0.5f) ? F3{n.y,-n.x,0} : F3{0,n.z,-n.y});
    p.t2=p.t1.cross(n);
    p.friction=rootOf(float(bodies[c.a].friction)*float(bodies[c.b].friction));
    p.restitution=float(std::max(bodies[c.a].restitution,bodies[c.b].restitution));
    p.rolling=step.rolling;
    const auto& response=coefficients[!a.moving || !b.moving];
    p.bias=response.bias, p.massScale=response.massScale, p.impulseScale=response.impulseScale;
}

void recoverFriction(Constraint& c, const BoxContactMemory& last, float warmScale) {
    c.load.tangent1=warmScale*c.patch.t1.dot(narrow(last.tangent));
    c.load.tangent2=warmScale*c.patch.t2.dot(narrow(last.tangent));
    c.load.twist=warmScale*last.twist, c.load.rolling=warmScale*narrow(last.rolling);
}

unsigned char roles(const BodyData& a, const BodyData& b) {
    return a.dynamic | (b.dynamic << 1) | ((a.invMass > 0) << 2) | ((b.invMass > 0) << 3);
}

// Признак относится только к местам хранения. Тела могут двигаться, все массы и импульсы считаются заново.
bool retainsSlots(const std::vector<ContactPair>& pairs, size_t count) {
    size_t slot=0;
    for (const auto& pair : pairs) {
        if (!pair.manifold.count && pair.recycledIndex<0) continue;
        if (pair.recycledIndex<0 || size_t(pair.recycledIndex)!=slot) return false;
        ++slot;
    }
    return slot==count;
}
} // namespace

void prepare(PairList& out, const std::vector<ContactPair>& pairs, const std::vector<Body>& bodies,
             const StepArray<BodyData>& data, const StepArray<FState>& states, std::vector<BoxContactMemory>& cache, std::vector<BoxContactMemory>& next,
             const Step& step, const BoxContactGaps& gaps, float warmScale) {
    const bool retained=retainsSlots(pairs,cache.size());
    auto& destination=retained ? cache : next;
    if (!retained) destination.resize(pairs.size());
    out.contacts.reserve(pairs.size());
    out.bodies=data.data();
    const std::array<ContactSoftness,2> coefficients{softness(step,false),softness(step,true)};
    size_t cursor=0;
    for (const auto& pair:pairs) {
        if (!pair.manifold.count && pair.recycledIndex<0) continue;
        const PairFinder::Key key{pair.a,pair.b,pair.partA,pair.partB};
        if (retained) cursor=out.contacts.size();
        else while (cursor<cache.size() && cache[cursor].key<key) ++cursor;
        static const BoxContactMemory empty{};
        const bool cached=cursor<cache.size() && cache[cursor].key==key &&
            (pair.recycledIndex>=0 || RecycledContacts::sameShapes(cache[cursor].anchors,bodies[pair.a],bodies[pair.b],key));
        const auto& last=cached ? cache[cursor] : empty;
        const size_t slot=out.contacts.size();
        auto& entry=destination[slot];
        if (!retained) { entry.key=key; entry.color=last.color; }
        auto& c=out.contacts.emplace_back(); c.cache=int(slot);
        materials(c,pair,bodies,data,step,coefficients);
        takePoints(c,entry,last,pair,bodies,states,gaps,warmScale);
        if (c.count==0) {
            out.contacts.pop_back();
            continue;
        }
        const unsigned char mask=roles(data[c.a],data[c.b]);
        out.sameTopology &= cached && cursor==slot && mask==last.bodyRoles;
        entry.bodyRoles=mask;
        if (c.patch.rolling>0) prepareRolling(c.patch,data[c.a].inertia,data[c.b].inertia);
        recoverFriction(c,last,warmScale);
        // Порог скорости относится к отскоку точки. Фаза коррекции включена для любой упругой площадки.
        out.bounce |= c.patch.restitution>0;
    }
    out.sameTopology &= out.contacts.size()==cache.size();
    if (!retained) { next.resize(out.contacts.size()); cache.swap(next); }
}

void store(const PairList& list, std::vector<BoxContactMemory>& cache) {
    for (const auto& c:list.contacts) {
        auto& entry=cache[c.cache];
        const WarmLoad<float>& load=c.scalar<0 ? c.load : static_cast<const WarmLoad<float>&>(list.scalar[c.scalar].load);
        entry.normal=load.normal;
        entry.tangent=real(load.tangent1*c.patch.t1+load.tangent2*c.patch.t2);
        entry.rolling=real(load.rolling), entry.twist=load.twist;
    }
}
} // namespace kp::boxstep
