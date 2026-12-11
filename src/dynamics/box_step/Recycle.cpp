#include "Recycle.h"
#include <algorithm>

namespace kp::boxstep {
namespace {
constexpr Real kRecycleDistance=Real(0.05); // м, 10 линейных допусков Box3D
constexpr Real kCosHalfAngleSquared=Real(0.99240388);
Real dot(Quaternion a,Quaternion b) { return a.w*b.w+a.x*b.x+a.y*b.y+a.z*b.z; }
Vector3 magnitudes(Vector3 p) { return {abs(p.x),abs(p.y),abs(p.z)}; }
Vector3 maxOf(Vector3 a, Vector3 b) { return {std::max(a.x,b.x),std::max(a.y,b.y),std::max(a.z,b.z)}; }
bool same(Transform a,Transform b) {
    return (a.position-b.position).lengthSquare()==0 && a.orientation.w==b.orientation.w && a.orientation.x==b.orientation.x
           && a.orientation.y==b.orientation.y && a.orientation.z==b.orientation.z;
}

Vector3 extent(const Body& body) {
    if (!body.shape || (body.isStatic() && !isDriven(body))) return {};
    Vector3 result{};
    for (int i=0;i<body.partCount();++i) {
        const Body part=body.part(i);
        if (!part.shape) continue;
        const Transform t=part.placed ? part.placement : Transform{};
        const auto support=[&](Vector3 d) { return t.point(part.shape->support(t.localDirection(d))).dot(d)+part.shape->radius; };
        result=maxOf(result,{std::max(support({1,0,0}),support({-1,0,0})),std::max(support({0,1,0}),support({0,-1,0})),
                             std::max(support({0,0,1}),support({0,0,-1}))});
    }
    return result;
}

bool fits(const BoxAnchorFrame& e,const Body& a,const Body& b,Vector3 radius) {
    const Real ca=dot(a.orientation,e.turnA),cb=dot(b.orientation,e.turnB);
    if (std::min(ca*ca,cb*cb)<=kCosHalfAngleSquared) return false;
    const Vector3 dc=b.position-a.position;
    const Real d2=(a.orientation.rotateInverse(dc)-e.relativePosition).lengthSquare();
    if (d2>=kRecycleDistance*kRecycleDistance) return false;
    const Quaternion ref=e.turnA.conjugate()*e.turnB, now=a.orientation.conjugate()*b.orientation;
    const Quaternion q=ref.conjugate()*now;
    const Vector3 u=magnitudes({q.x,q.y,q.z});
    const Vector3 arc{u.y*radius.z+u.z*radius.y,u.z*radius.x+u.x*radius.z,u.x*radius.y+u.y*radius.x};
    const Real slack=kRecycleDistance-sqrt(d2);
    return 4*arc.lengthSquare()<slack*slack;
}
Transform placement(const Body& b, int part) {
    if (b.parts) return (*b.parts)[size_t(part)].placement;
    return b.placed ? b.placement : Transform{};
}
const ConvexShape* shapeOf(const Body& b, int part) {
    return b.parts ? (*b.parts)[size_t(part)].shape.get() : b.shape.get();
}
} // namespace

RecycledContacts::RecycledContacts(const std::vector<BoxContactMemory>& cache,const std::vector<Body>& bodies)
    : cache_(cache), bodies_(bodies) {
    extents_.reserve(bodies.size());
    for (const auto& b:bodies) extents_.push_back(extent(b));
}

bool RecycledContacts::recover(size_t index, const PairFinder::Key& key, ContactPair& out) const {
    if (index == cache_.size() || cache_[index].key != key) return false;
    const auto& entry = cache_[index];
    const auto& e = entry.anchors;
    const Body& a = bodies_[key[0]];
    const Body& b = bodies_[key[1]];
    if (!sameShapes(e,a,b,key)) return false;
    if (!fits(e,a,b,maxOf(extents_[key[0]],extents_[key[1]]))) return false;
    const auto qa=a.orientation*e.turnA.conjugate(), qb=b.orientation*e.turnB.conjugate();
    const Vector3 dc=b.position-a.position;
    out.a=key[0],out.b=key[1],out.partA=key[2],out.partB=key[3],out.recycledIndex=int(index);
    out.manifold.normal=e.normal;
    Real least=std::numeric_limits<Real>::infinity();
    for (int i=0;i<entry.count;++i) {
        const auto ra=qa.rotate(e.a[i]), rb=qb.rotate(e.b[i]);
        const Real gap=e.gap[i]+(dc+(rb-ra)).dot(e.normal);
        const Vector3 half=(0.5*e.gap[i])*e.normal;
        out.manifold.add({a.position+ra-half,b.position+rb+half,gap,entry.features[i]});
        least=std::min(least,gap);
    }
    out.distance=std::max(Real(0),least);
    return true;
}

bool RecycledContacts::sameShapes(const BoxAnchorFrame& e, const Body& a, const Body& b, const PairFinder::Key& key) {
    const auto* sa = shapeOf(a,key[2]);
    const auto* sb = shapeOf(b,key[3]);
    return sa && sb && e.shapeA == sa && e.shapeB == sb && e.radiusA == sa->radius && e.radiusB == sb->radius
        && same(e.placementA,placement(a,key[2])) && same(e.placementB,placement(b,key[3]));
}

void RecycledContacts::remember(BoxAnchorFrame& e,const Body& a,const Body& b,const ContactPair& pair) {
    e.normal=pair.manifold.normal, e.relativePosition=a.orientation.rotateInverse(b.position-a.position);
    e.turnA=a.orientation, e.turnB=b.orientation;
    e.shapeA=shapeOf(a,pair.partA),e.shapeB=shapeOf(b,pair.partB);
    e.radiusA=e.shapeA->radius,e.radiusB=e.shapeB->radius;
    e.placementA=placement(a,pair.partA),e.placementB=placement(b,pair.partB);
}
} // namespace kp::boxstep
