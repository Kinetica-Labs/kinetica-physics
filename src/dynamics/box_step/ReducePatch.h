#pragma once
#include "ContactData.h"
#include <algorithm>

namespace kp::boxstep {
struct PatchIndices {
    std::array<int,4> ids{0,1,2,3};
    int count;
};
namespace reduction {
constexpr float kBand = 0.02f; // м, полоса активной площадки
constexpr float kTie = 0.95f; // приоритет первой из геометрически близких точек
struct Vertex { F3 at; float gap; int id; };

inline F3 tangent(F3 n) {
    constexpr float a=0.67f,b=-0.42f;
    if (n.x< -0.5f || n.x>0.5f) return unit({a*n.y+b*n.z,-a*n.x,-b*n.x});
    if (n.y< -0.5f || n.y>0.5f) return unit({a*n.y,-a*n.x+b*n.z,-b*n.y});
    return unit({a*n.z,b*n.z,-a*n.x-b*n.y});
}
inline Vertex take(StepArray<Vertex>& points,int i) {
    const auto at=points[i];
    points[i]=points.back();
    points.pop_back();
    return at;
}
template<bool includeTie=false, class Score> int extreme(const StepArray<Vertex>& points,float minimum,Score score) {
    int best=-1;
    for (size_t i=0; i<points.size(); ++i) {
        const float value=score(points[i]);
        if (includeTie ? kTie*value>=minimum : kTie*value>minimum) minimum=value,best=int(i);
    }
    return best;
}
inline PatchIndices choose(StepArray<Vertex>& points,F3 n) {
    const F3 direction=tangent(n);
    PatchIndices chosen{{},0};
    int best=extreme(points,-std::numeric_limits<float>::max(),[&](Vertex p){
        return p.gap<=kBand ? direction.dot(p.at)-p.gap : -std::numeric_limits<float>::infinity();
    });
    if (best<0) return chosen;
    const auto a=take(points,best);
    chosen.ids[chosen.count++]=a.id;
    best=extreme(points,0,[&](Vertex p) {
        const F3 d=p.at-a.at, v=d-n.dot(d)*n;
        const float penetration=std::max(0.0f,-p.gap);
        return v.dot(v)+4*penetration*penetration;
    });
    if (best<0) return chosen;
    const auto b=take(points,best);
    const F3 ab=b.at-a.at, planar=ab-n.dot(ab)*n;
    const float depth=std::max(0.0f,-b.gap);
    if (planar.dot(planar)+4*depth*depth<kBand*kBand) return chosen;
    chosen.ids[chosen.count++]=b.id;
    const auto area=[&](F3 p){ return n.dot(ab.cross(p-a.at)); };
    best=extreme<true>(points,kBand*kBand,[&](Vertex p){ return float(kp::abs(area(p.at))); });
    if (best<0) return chosen;
    const auto c=take(points,best);
    chosen.ids[chosen.count++]=c.id;
    const float sign=area(c.at)<0 ? -1.0f : 1.0f;
    best=extreme(points,kBand*kBand,[&](Vertex p) {
        return std::max({sign*n.dot((p.at-a.at).cross(ab)),sign*n.dot((p.at-b.at).cross(c.at-b.at)),
                         sign*n.dot((p.at-c.at).cross(a.at-c.at))});
    });
    if (best>=0) chosen.ids[chosen.count++]=points[best].id;
    return chosen;
}
} // namespace reduction

inline PatchIndices vertices(const ContactPair& pair,const std::vector<Body>& bodies) {
    const ContactManifold& m=pair.manifold;
    if (m.count<=4) return {{0,1,2,3},m.count};
    const Transform reference=m.faceOnB ? bodies[pair.b].part(pair.partB).pose() : bodies[pair.a].part(pair.partA).pose();
    const F3 normal=narrow(reference.localDirection(m.faceOnB ? -m.normal : m.normal));
    StepArray<reduction::Vertex> points;
    points.reserve(m.count);
    for (int i=0; i<m.count; ++i) {
        const auto& p=m.points[i];
        const Vector3 middle=0.5*(reference.localPoint(p.onA)+reference.localPoint(p.onB));
        points.push_back({narrow(middle),float(p.separation),i});
    }
    return reduction::choose(points,normal);
}
} // namespace kp::boxstep
