#include "ContactConstraint.h"
#include "../contact/Recycle.h"
#include "../collision/ReducePatch.h"
#include "../threads/ColorPass.h"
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

void preparePoint(ContactConstraint& c, int i, const ContactMemory& next, const ContactMemory& last,
                  const StepArray<BodyState>& states, float warm) {
    if (c.patch.restitution>0) {
        const auto& a=states[c.a]; const auto& b=states[c.b];
        const auto ra=c.armA(i), rb=c.armB(i);
        c.approach[i]=((b.v+b.w.cross(rb))-(a.v+a.w.cross(ra))).dot(c.patch.normal);
    }
    for (int j=0; j<last.count; ++j) if (next.features[i]==last.features[j]) {
        c.load.normal[i]=warm*last.normal[j];
        break;
    }
}

// Поворот тела с опорной позы площадки; меньше angle — плечо остаётся, как у Box3D.
Rotation<float> turnSince(Quaternion now, Quaternion reference, float angle) {
    const Quaternion q=now*reference.conjugate();
    const Real half=Real(0.5f*angle);
    if (q.x*q.x+q.y*q.y+q.z*q.z<half*half) return {{},1};
    return narrow(q);
}

void takePoints(ContactConstraint& c, ContactMemory& next, const ContactMemory& last, const ContactPair& pair,
                const std::vector<Body>& bodies, const StepArray<BodyState>& states, const RecycledContactGaps& gaps, float warm, float turn) {
    c.anchors=&next.anchors;
    c.turnA=c.turnB={{},1}, c.turned=false;
    if (pair.recycledIndex>=0) {
        c.count=next.count=last.count;
        if (&next!=&last) { next.anchors=last.anchors; next.features=last.features; }
        const auto& e=next.anchors;
        if (e.pinnedA) c.turnA=turnSince(bodies[c.a].orientation,e.reference.turnA,turn);
        if (e.pinnedB) c.turnB=turnSince(bodies[c.b].orientation,e.reference.turnB,turn);
        c.turned=c.turnA.w<1 || c.turnB.w<1;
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

void materials(ContactConstraint& c, const ContactPair& pair, const std::vector<Body>& bodies, const StepArray<BodySolverData>& data,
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

void recoverFriction(ContactConstraint& c, const ContactMemory& last, float warmScale) {
    c.load.tangent1=warmScale*c.patch.t1.dot(narrow(last.tangent));
    c.load.tangent2=warmScale*c.patch.t2.dot(narrow(last.tangent));
    c.load.twist=warmScale*last.twist, c.load.rolling=warmScale*narrow(last.rolling);
}

unsigned char roles(const BodySolverData& a, const BodySolverData& b) {
    return a.dynamic | (b.dynamic << 1) | ((a.invMass > 0) << 2) | ((b.invMass > 0) << 3);
}

// Заранее нумеруем выходы. При переносе всех площадок по тем же номерам
// каждая задача может обновить свою старую запись на месте.
struct Slots {
    StepArray<const ContactPair*> active;
    bool retained=true;
    Slots(const std::vector<ContactPair>& pairs,size_t previous,bool parallel) {
        if (parallel) active.reserve(pairs.size());
        size_t slot=0;
        for (const auto& pair:pairs) {
            if (!pair.manifold.count && pair.recycledIndex<0) continue;
            retained &= pair.recycledIndex>=0 && size_t(pair.recycledIndex)==slot;
            ++slot;
            if (parallel) active.push_back(&pair);
            else if (!retained) return;
        }
        retained &= slot==previous;
    }
};

struct Prepared {
    bool same=true, bounce=false, dropped=false;
};

struct Preparation {
    const Slots& slots;
    const std::vector<ContactPair>& pairs;
    const std::vector<Body>& bodies;
    const StepArray<BodySolverData>& data;
    const StepArray<BodyState>& states;
    const std::vector<ContactMemory>& cache;
    const Step& step;
    const RecycledContactGaps& gaps;
    float warm;
    std::array<ContactSoftness,2> coefficients;

    template<bool parallel> Prepared fill(size_t begin,size_t end,RawArray<ContactConstraint>& contacts,std::vector<ContactMemory>& destination) const {
        Prepared result;
        size_t cursor=begin ? kNoPlace : 0;
        const auto before=[](const ContactMemory& m,const EntryKey& k) { return m.key<k; };
        for (size_t i=begin;i<end;++i) {
            const auto& pair=parallel ? *slots.active[i] : pairs[i];
            if (!parallel && !pair.manifold.count && pair.recycledIndex<0) continue;
            const size_t slot=parallel ? i : contacts.size();
            const PairFinder::Key key{pair.a,pair.b,pair.partA,pair.partB};
            if (slots.retained) cursor=slot;
            else if (cursor==kNoPlace) seekEntry(cache,key,&cursor,before);
            else while (cursor<cache.size() && cache[cursor].key<key) ++cursor;
            static const ContactMemory empty{};
            const bool cached=cursor<cache.size() && cache[cursor].key==key &&
                (pair.recycledIndex>=0 || RecycledContacts::sameShapes(cache[cursor].anchors,bodies[pair.a],bodies[pair.b],key));
            const auto& last=cached ? cache[cursor] : empty;
            auto& entry=destination[slot];
            if (!slots.retained) { entry.key=key; entry.color=last.color; }
            auto& c=parallel ? contacts.make(slot) : contacts.emplace_back();
            c.cache=int(slot);
            materials(c,pair,bodies,data,step,coefficients);
            takePoints(c,entry,last,pair,bodies,states,gaps,warm,step.anchorTurn);
            if (!c.count) {
                if (parallel) result.dropped=true;
                else contacts.pop_back();
                continue;
            }
            const unsigned char mask=roles(data[c.a],data[c.b]);
            result.same &= cached && cursor==slot && mask==last.bodyRoles;
            entry.bodyRoles=mask;
            if (c.patch.rolling>0) prepareRolling(c.patch,data[c.a].inertia,data[c.b].inertia);
            recoverFriction(c,last,warm);
            result.bounce |= c.patch.restitution>0;
        }
        return result;
    }
};

// После редукции многоугольника за полосой 20 мм может не остаться точек.
// При уплотнении одновременно переносим запись памяти и указатель на плечи.
void compact(PairList& out,std::vector<ContactMemory>& entries) {
    size_t to=0;
    for (size_t from=0;from<out.contacts.size();++from) {
        if (!out.contacts[from].count) continue;
        if (to!=from) {
            entries[to]=entries[from];
            auto& c=out.contacts[to];
            c=out.contacts[from];
            c.cache=int(to);
            c.anchors=&entries[to].anchors;
        }
        ++to;
    }
    out.contacts.resize(to);
    entries.resize(to);
    out.sameTopology=false;
}
} // namespace

void prepare(PairList& out, const std::vector<ContactPair>& pairs, const std::vector<Body>& bodies,
             const StepArray<BodySolverData>& data, const StepArray<BodyState>& states, std::vector<ContactMemory>& cache, std::vector<ContactMemory>& next,
             const Step& step, const RecycledContactGaps& gaps, float warmScale) {
    const bool parallel=out.task && pairs.size()>=kParallelContacts;
    const Slots slots(pairs,cache.size(),parallel);
    const size_t count=parallel ? slots.active.size() : pairs.size();
    auto& destination=slots.retained ? cache : next;
    if (!slots.retained) destination.resize(count);
    out.bodies=data.data();
    const Preparation plan{slots,pairs,bodies,data,states,cache,step,gaps,warmScale,{softness(step,false),softness(step,true)}};
    if (!parallel) {
        out.contacts.reserve(count);
        const auto result=plan.fill<false>(0,count,out.contacts,destination);
        out.sameTopology=result.same && out.contacts.size()==cache.size();
        out.bounce=result.bounce;
        if (!slots.retained) { next.resize(out.contacts.size()); cache.swap(next); }
        return;
    }
    out.contacts.resize(count);
    constexpr size_t grain=32;
    StepArray<Prepared> results((count+grain-1)/grain);
    if (count) ColorPass{out.task}.run(Work::prepare,count,kParallelContacts,grain,[&](size_t begin,size_t end) {
        results[begin/grain]=plan.fill<true>(begin,end,out.contacts,destination);
    });
    bool dropped=false;
    for (const auto& result:results) {
        out.sameTopology &= result.same;
        out.bounce |= result.bounce;
        dropped |= result.dropped;
    }
    if (dropped) compact(out,destination);
    out.sameTopology &= out.contacts.size()==cache.size();
    if (!slots.retained) cache.swap(next);
}

void store(const PairList& list, std::vector<ContactMemory>& cache) {
    ColorPass{list.task}.run(Work::store,list.contacts.size(),kParallelContacts,32,[&](size_t begin,size_t end) {
        for (size_t i=begin;i<end;++i) {
            const auto& c=list.contacts[i];
            auto& entry=cache[c.cache];
            const WarmLoad<float>& load=c.scalar<0 ? c.load : static_cast<const WarmLoad<float>&>(list.scalar[c.scalar].load);
            entry.normal=load.normal;
            entry.tangent=real(load.tangent1*c.patch.t1+load.tangent2*c.patch.t2);
            entry.rolling=real(load.rolling), entry.twist=load.twist;
        }
    });
}
} // namespace kp::boxstep
