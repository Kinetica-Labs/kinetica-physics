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
constexpr Real slop = 0.005; // м, B3_LINEAR_SLOP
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
// Для каждой точки радиуса R от центра масс проекция пути лежит между
// проекциями концов с запасом R (1 − cos(θ/2)) для кратчайшего nlerp.
// Берём ось, на которой центр части дальше всего за бруском опоры.
bool misses(const Bounds& bounds, const Body& part, const Sweep& sweep, const Transform& end) {
    const auto& p = part.position;
    Real best = 0;
    Vector3 n;
    const auto choose = [&](Real d, Vector3 axis) {
        if (d > best) best = d, n = axis;
    };
    choose(p.x-bounds.upper.x,{1,0,0}); choose(bounds.lower.x-p.x,{-1,0,0});
    choose(p.y-bounds.upper.y,{0,1,0}); choose(bounds.lower.y-p.y,{0,-1,0});
    choose(p.z-bounds.upper.z,{0,0,1}); choose(bounds.lower.z-p.z,{0,0,-1});
    if (best <= 0) return false;
    const Real norm = (part.orientation*part.orientation.conjugate()).w;
    const Real turnNorm = (sweep.turn*sweep.turn.conjugate()).w;
    if (abs(norm-1) > 1e-6 || abs(turnNorm-1) > 1e-6) return false;
    const Real r = part.shape->boundingRadius();
    const Real radius = (p-sweep.origin).length()+r;
    const Real slack = radius*(1-sweep.turn.w+1e-5)+part.shape->radius+1.25*slop;
    const Real last = best+n.dot(end.position-p);
    if (std::min(best,last) > r+slack) return true;
    const auto extent = [&](Quaternion q) {
        const Vector3 d=q.rotateInverse(-n);
        return d.dot(part.shape->support(d));
    };
    return best > extent(part.orientation)+slack && last > extent(end.orientation)+slack;
}

// На текущей разделяющей оси за единицу доли кадра расстояние может сократиться
// максимум на −n·Δx + ωmax R метров. Для nlerp ωmax = 4 sin(θ/2)/(1+cos(θ/2)).
Real firstHit(const Body& fixed, const Body& part, const Sweep& sweep, Real limit) {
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

Real ShapePairSearch::sweepFraction(int id, const std::vector<Body>& bodies, Vector3 delta, Quaternion turn) const {
    if (m_fixedCount == 0) return 1;
    if (turn.w < 0) turn = {-turn.w,-turn.x,-turn.y,-turn.z};
    const Real chord = 2*Vector3{turn.x,turn.y,turn.z}.length();
    if (delta.length()+chord*m_outer[id] <= safety*m_firstExtent[id]) return 1;
    const Sweep sweep{bodies[id].position,delta,turn,chord,2*chord/(1+turn.w)};
    Real limit = 1;
    const auto allowed = [&](int other) {
        const int b = m_proxyOwners[other].first;
        if (!bodies[b].isStatic() || isDriven(bodies[b]) || !touches(bodies[b].filter,bodies[id].filter)) return false;
        const auto ordered = std::make_pair(std::min(id,b),std::max(id,b));
        return !std::binary_search(m_jointExcluded.begin(),m_jointExcluded.end(),ordered);
    };
    if (m_fixedCount == 1 && !allowed(m_fixedIndex)) return 1;
    for (int k=m_firstProxy[id]; k<m_firstProxy[id+1]; ++k) {
        const Body& part = m_proxies[k];
        if (!part.shape) continue;
        const auto end = sweep.pose(part,1);
        const Real travel = (end.position-part.position).length()+chord*part.boundingRadius();
        if (travel <= safety*m_extent[k].inner) continue;
        if (m_fixedCount == 1) {
            if (!misses(m_fixedBounds,part,sweep,end)) limit = firstHit(m_proxies[m_fixedIndex],part,sweep,limit);
            continue;
        }
        m_tree.query(sweep.bounds(part),[&](int other) {
            if (allowed(other)) limit = firstHit(m_proxies[other],part,sweep,limit);
        });
    }
    return limit;
}

// На следующем дискретном поиске быстрое тело получает новую площадку. Импульс
// контакта может погасить перемещение, поэтому эталон проверяет и скорость за dt.
Real ShapePairSearch::finishMotion(int id, const std::vector<Body>& bodies, Vector3 delta, Quaternion turn,
                                 Vector3 velocity, Vector3 omega, Real dt) {
    const Quaternion q=bodies[id].orientation;
    const Vector3 e=m_recycleExtent[id];
    const Real motion=delta.length()+2*angularExtent(q.rotateInverse({turn.x,turn.y,turn.z}),e).length();
    const Real rate=velocity.length()+angularExtent(q.rotateInverse(omega),e).length();
    m_fast[id]=std::max(motion,dt*rate)>safety*m_firstExtent[id];
    return m_fast[id] ? sweepFraction(id,bodies,delta,turn) : 1;
}
} // namespace kp
