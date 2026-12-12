#pragma once
// Дополнительная проверка выбранного ключа: проекции трёх пар форм на одну мировую ось.
// n направлена A→B. min_B(n)−max_A(n)>0 (метры) даёт разделяющий интервал.
namespace projections {
struct Span { double lo,hi; };

inline kp::Vector3 vector(b3Vec3 v) { return {v.x,v.y,v.z}; }
inline kp::Transform pose(b3WorldTransform t) {
    return {{t.p.x,t.p.y,t.p.z},{t.q.s,t.q.v.x,t.q.v.y,t.q.v.z}};
}

inline Span span(const kp::Body& shape,kp::Vector3 n) {
    const auto t=shape.pose();
    const auto v=t.localDirection(n);
    const auto support=[&](kp::Vector3 d){return n.dot(t.point(shape.shape->support(d)));};
    return {support(-v)-shape.shape->radius,support(v)+shape.shape->radius};
}

inline Span span(const ReferenceShape& shape,kp::Transform t,kp::Vector3 n) {
    if (!shape.hull) {
        const auto d=n.dot(t.point(vector(shape.sphere.center)));
        return {d-shape.sphere.radius,d+shape.sphere.radius};
    }
    const auto* vertices=b3GetHullPoints(shape.hull);
    Span s{std::numeric_limits<double>::infinity(),-std::numeric_limits<double>::infinity()};
    for (int i=0;i<shape.hull->vertexCount;++i) {
        const auto d=n.dot(t.point(vector(vertices[i])));
        s.lo=std::min(s.lo,d); s.hi=std::max(s.hi,d);
    }
    return s;
}

struct Pair {
    kp::Body originalA,originalB,matchedA,matchedB;
    const ReferenceShape& a;
    const ReferenceShape& b;
    kp::Transform ta,tb;

    Pair(const Replay& r,const Key& k)
        :originalA(posewitness::proxy(r.original.world.at(k[0]),k[2])),originalB(posewitness::proxy(r.original.world.at(k[1]),k[3])),
         matchedA(posewitness::proxy(r.matched.world.at(k[0]),k[2])),matchedB(posewitness::proxy(r.matched.world.at(k[1]),k[3])),
         a(r.reference.shape(k[0],k[2])),b(r.reference.shape(k[1],k[3])),
         ta(pose(r.reference.transforms[a.body])),tb(pose(r.reference.transforms[b.body])) {}

    static void result(std::ostream& out,Span a,Span b) {
        out<<"{\"a_m\":["<<a.lo<<','<<a.hi<<"],\"b_m\":["<<b.lo<<','<<b.hi<<"],\"gap_m\":"<<b.lo-a.hi<<'}';
    }
    void axis(std::ostream& out,kp::Vector3 n) const {
        if (n.lengthSquare()==0) { out<<"null"; return; }
        n=(1/n.length())*n;
        out<<"{\"world\":"; posewitness::vector(out,n);
        out<<",\"original\":"; result(out,span(originalA,n),span(originalB,n));
        out<<",\"matched\":"; result(out,span(matchedA,n),span(matchedB,n));
        out<<",\"native\":"; result(out,span(a,ta,n),span(b,tb,n));
        out<<'}';
    }
    static kp::Vector3 kineticaAxis(const kp::Body& a,const kp::Body& b) {
        const kp::StepMemory scratch;
        const auto p=kp::examineIncidentPair(a,b,posewitness::bandMetres,kp::SoftStep{}.edgeSlop,nullptr,posewitness::bandMetres);
        return p && p->manifold.count ? p->manifold.normal : kp::Vector3{};
    }
    static kp::Vector3 edge(const b3HullData& hull,int index) {
        const auto* e=b3GetHullEdges(&hull);
        const auto* v=b3GetHullPoints(&hull);
        return vector(v[e[e[index].twin].origin])-vector(v[e[index].origin]);
    }
    kp::Vector3 nativeAxis(const NativeContact& n) const {
        if (!n.points.empty()) return n.swapped ? -tb.direction(vector(n.normal)) : ta.direction(vector(n.normal));
        if (!a.hull || !b.hull) return {};
        if (n.sat.type==b3_faceAxisA) return ta.direction(vector(b3GetHullPlanes(a.hull)[n.sat.indexA].normal));
        if (n.sat.type==b3_faceAxisB) return -tb.direction(vector(b3GetHullPlanes(b.hull)[n.sat.indexB].normal));
        if (n.sat.type!=b3_edgePairAxis) return {};
        const auto v=ta.direction(edge(*a.hull,n.sat.indexA)).cross(tb.direction(edge(*b.hull,n.sat.indexB)));
        const auto x=span(a,ta,v),y=span(b,tb,v);
        return y.lo-x.hi>=x.lo-y.hi ? v : -v;
    }
};

inline void write(std::ostream& out,const Replay& r,const Key& key) {
    Pair pair(r,key);
    NativeContact b;
    referenceContact(pair.a,pair.b,r.reference.transforms,&b);
    out<<",\"projection_axes\":{\"original\":";
    pair.axis(out,Pair::kineticaAxis(pair.originalA,pair.originalB));
    out<<",\"matched\":"; pair.axis(out,Pair::kineticaAxis(pair.matchedA,pair.matchedB));
    out<<",\"native\":"; pair.axis(out,pair.nativeAxis(b));
    out<<'}';
}
} // namespace projections
