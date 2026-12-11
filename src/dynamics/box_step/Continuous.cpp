#include <dynamics/box_step/ShapePairs.h>
#include <collision/narrowphase/Gjk.h>
#include <algorithm>

namespace kp {
namespace {
// Траектория центра масс в мире линейна, поворот задаётся нормированной интерполяцией.
Quaternion atFraction(Quaternion turn, Real t) {
    return Quaternion{1+t*(turn.w-1),t*turn.x,t*turn.y,t*turn.z}.unit();
}
Vector3 angularExtent(Vector3 axis, Vector3 extent) {
    const Vector3 u{abs(axis.x),abs(axis.y),abs(axis.z)};
    return {u.y*extent.z+u.z*extent.y,u.z*extent.x+u.x*extent.z,u.x*extent.y+u.y*extent.x};
}
constexpr Real safety = 0.5; // доля минимального радиуса формы
struct Sweep {
    Vector3 origin, delta;
    Quaternion turn;
    Real chord, angleRate;
    Transform pose(const Body& part, Real t) const {
        const Quaternion q = atFraction(turn,t);
        return {origin+t*delta+q.rotate(part.position-origin),q*part.orientation};
    }
    Bounds bounds(const Body& part) const {
        const Vector3 end = pose(part,1).position;
        const Real radius = part.shape->boundingRadius() + part.shape->radius + chord*(part.position-origin).length();
        const Vector3 pad{radius,radius,radius};
        return enclosing({part.position-pad,part.position+pad},{end-pad,end+pad});
    }
};
// На текущей разделяющей оси за единицу доли кадра расстояние может сократиться
// максимум на −n·Δx + ωmax R метров. Для nlerp ωmax = 4 sin(θ/2)/(1+cos(θ/2)).
Real firstHit(const Body& fixed, const Body& part, const Sweep& sweep, Real limit) {
    constexpr Real slop = 0.005; // м, B3_LINEAR_SLOP
    const Real radii = fixed.shape->radius + part.shape->radius;
    const Real target = std::max(slop-radii,-slop);
    const Real rotation = sweep.angleRate*((part.position-sweep.origin).length()+part.shape->boundingRadius());
    Real t = 0;
    for (int i=0; i<25; ++i) {
        const auto gap = closestPoints(*fixed.shape,fixed.pose(),*part.shape,sweep.pose(part,t));
        if (gap.coresOverlap || gap.distance <= target+0.25*slop) return t > 0 ? t : limit;
        const Real approach = rotation-gap.normal.dot(sweep.delta);
        if (approach <= 0) break;
        t += (gap.distance-target)/approach;
        if (t >= limit) break;
    }
    return limit;
}
} // namespace

Real BoxShapePairs::sweepFraction(int id, const std::vector<Body>& bodies, Vector3 delta, Quaternion turn) const {
    if (turn.w < 0) turn = {-turn.w,-turn.x,-turn.y,-turn.z};
    const Real chord = 2*Vector3{turn.x,turn.y,turn.z}.length();
    if (delta.length()+chord*outer_[id] <= safety*firstExtent_[id]) return 1;
    const Sweep sweep{bodies[id].position,delta,turn,chord,2*chord/(1+turn.w)};
    Real limit = 1;
    for (int k=first_[id]; k<first_[id+1]; ++k) {
        const Body& part = shapes_[k];
        if (!part.shape) continue;
        const Real travel = (sweep.pose(part,1).position-part.position).length()+chord*part.boundingRadius();
        if (travel <= safety*extent_[k].inner) continue;
        tree_.query(sweep.bounds(part),[&](int other) {
            const int b = owners_[other].first;
            if (!bodies[b].isStatic() || isDriven(bodies[b]) || !touches(bodies[b].filter,bodies[id].filter)) return;
            const auto ordered = std::make_pair(std::min(id,b),std::max(id,b));
            if (!std::binary_search(blocked_.begin(),blocked_.end(),ordered))
                limit = firstHit(shapes_[other],part,sweep,limit);
        });
    }
    return limit;
}

// На следующем дискретном поиске быстрое тело получает новую площадку. Импульс
// контакта может погасить перемещение, поэтому эталон проверяет и скорость за dt.
Real BoxShapePairs::finishMotion(int id, const std::vector<Body>& bodies, Vector3 delta, Quaternion turn,
                                 Vector3 velocity, Vector3 omega, Real dt) {
    const Quaternion q=bodies[id].orientation;
    const Vector3 e=recycleExtent_[id];
    const Real motion=delta.length()+2*angularExtent(q.rotateInverse({turn.x,turn.y,turn.z}),e).length();
    const Real rate=velocity.length()+angularExtent(q.rotateInverse(omega),e).length();
    fast_[id]=std::max(motion,dt*rate)>safety*firstExtent_[id];
    return fast_[id] ? sweepFraction(id,bodies,delta,turn) : 1;
}
} // namespace kp
