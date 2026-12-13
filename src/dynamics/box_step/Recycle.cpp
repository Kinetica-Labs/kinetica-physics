#include "Recycle.h"
#include <algorithm>

namespace kp::boxstep {
namespace {
constexpr Real kRecycleDistance=Real(0.05); // м, 10 линейных допусков Box3D
bool same(Transform a,Transform b) {
    return (a.position-b.position).lengthSquare()==0 && a.orientation.w==b.orientation.w && a.orientation.x==b.orientation.x
           && a.orientation.y==b.orientation.y && a.orientation.z==b.orientation.z;
}

Transform placement(const Body& b, int part) {
    if (b.parts) return (*b.parts)[size_t(part)].placement;
    return b.placed ? b.placement : Transform{};
}
const ConvexShape* shapeOf(const Body& b, int part) {
    return b.parts ? (*b.parts)[size_t(part)].shape.get() : b.shape.get();
}
// Многогранник касается своей точкой; шар, капсула и бок цилиндра катятся, и точка касания по ним бежит.
bool pinned(const ConvexShape& shape, Quaternion turn, Vector3 normal) {
    const ShapeKind kind=shape.data().kind;
    if (kind==ShapeKind::Hull) return true;
    return kind==ShapeKind::Cylinder && std::abs(turn.rotate({0,1,0}).dot(normal))>Real(0.7);
}
} // namespace

bool RecycledContacts::recover(size_t index, const PairFinder::Key& key, ContactPair& out, std::array<Real,4>* gaps) const {
    if (index == cache_.size() || cache_[index].key != key) return false;
    const auto& entry = cache_[index];
    const auto& e = entry.anchors;
    const Body& a = bodies_[key[0]];
    const Body& b = bodies_[key[1]];
    if (!sameShapes(e,a,b,key)) return false;
    if (!e.reference.fits(a,b,extents_[key[0]],extents_[key[1]],kRecycleDistance)) return false;
    const auto qa=a.orientation*e.reference.turnA.conjugate(), qb=b.orientation*e.reference.turnB.conjugate();
    const Vector3 dc=b.position-a.position;
    out.a=key[0],out.b=key[1],out.partA=key[2],out.partB=key[3],out.recycledIndex=int(index);
    out.manifold.normal=e.normal;
    Real least=std::numeric_limits<Real>::infinity();
    for (int i=0;i<entry.count;++i) {
        const auto ra=qa.rotate(e.a[i]), rb=qb.rotate(e.b[i]);
        const Real gap=e.gap[i]+(dc+(rb-ra)).dot(e.normal);
        if (gaps) (*gaps)[i]=gap;
        else {
            const Vector3 half=(0.5*e.gap[i])*e.normal;
            out.manifold.add({a.position+ra-half,b.position+rb+half,gap,entry.features[i]});
        }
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
    e.normal=pair.manifold.normal;
    e.reference=BoxRelativePose::of(a,b);
    e.shapeA=shapeOf(a,pair.partA),e.shapeB=shapeOf(b,pair.partB);
    e.radiusA=e.shapeA->radius,e.radiusB=e.shapeB->radius;
    e.placementA=placement(a,pair.partA),e.placementB=placement(b,pair.partB);
    e.pinnedA=pinned(*e.shapeA,a.orientation*e.placementA.orientation,e.normal);
    e.pinnedB=pinned(*e.shapeB,b.orientation*e.placementB.orientation,e.normal);
}
} // namespace kp::boxstep
