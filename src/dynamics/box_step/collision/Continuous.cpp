// Непрерывное столкновение быстрого тела с неподвижными, как b3SolveContinuous у Box3D: доля кадра до первого касания
// консервативным продвижением по пути «прямой сдвиг центра + нормированная интерполяция поворота».
#include <dynamics/box_step/ShapePairs.h>
#include <collision/narrowphase/Gjk.h>
#include <algorithm>

namespace kp {
namespace {
// Траектория центра масс в мире линейна, поворот задаётся нормированной интерполяцией.
Quaternion atFraction(Quaternion turn, Real t) {
    return Quaternion{1+t*(turn.w-1),t*turn.x,t*turn.y,t*turn.z}.unit();
}
// Наибольший сдвиг точки рамки extent при повороте с векторной частью axis (|axis| = sin(θ/2)), по осям.
Vector3 angularExtent(Vector3 axis, Vector3 extent) {
    const Vector3 sine{abs(axis.x),abs(axis.y),abs(axis.z)};
    return {sine.y*extent.z+sine.z*extent.y,sine.z*extent.x+sine.x*extent.z,sine.x*extent.y+sine.y*extent.x};
}
constexpr Real kLinearSlop = 0.005; // м, B3_LINEAR_SLOP
constexpr Real kSafety = 0.5; // доля минимального радиуса формы
struct Sweep {
    Vector3 origin, delta;
    Quaternion turn;
    Real chord, angleRate;
    Transform pose(const Body& part, Real t) const {
        const Quaternion turned = atFraction(turn,t);
        return {origin+t*delta+turned.rotate(part.position-origin),turned*part.orientation};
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
    const auto& center = part.position;
    Real ahead = 0;
    Vector3 axis;
    const auto consider = [&](Real distance, Vector3 side) {
        if (distance > ahead) ahead = distance, axis = side;
    };
    consider(center.x-bounds.upper.x,{1,0,0}); consider(bounds.lower.x-center.x,{-1,0,0});
    consider(center.y-bounds.upper.y,{0,1,0}); consider(bounds.lower.y-center.y,{0,-1,0});
    consider(center.z-bounds.upper.z,{0,0,1}); consider(bounds.lower.z-center.z,{0,0,-1});
    if (ahead <= 0) return false;
    const Real norm = (part.orientation*part.orientation.conjugate()).w;
    const Real turnNorm = (sweep.turn*sweep.turn.conjugate()).w;
    if (abs(norm-1) > 1e-6 || abs(turnNorm-1) > 1e-6) return false;
    const Real reach = part.shape->boundingRadius();
    const Real radius = (center-sweep.origin).length()+reach;
    const Real slack = radius*(1-sweep.turn.w+1e-5)+part.shape->radius+1.25*kLinearSlop;
    const Real last = ahead+axis.dot(end.position-center);
    if (std::min(ahead,last) > reach+slack) return true;
    const auto extent = [&](Quaternion turn) {
        const Vector3 direction=turn.rotateInverse(-axis);
        return direction.dot(part.shape->support(direction));
    };
    return ahead > extent(part.orientation)+slack && last > extent(end.orientation)+slack;
}

// На текущей разделяющей оси за единицу доли кадра расстояние может сократиться
// максимум на −n·Δx + ωmax R метров. Для nlerp ωmax = 4 sin(θ/2)/(1+cos(θ/2)).
Real firstHit(const Body& fixed, const Body& part, const Sweep& sweep, Real limit) {
    const Real radii = fixed.shape->radius + part.shape->radius;
    const Real target = std::max(kLinearSlop-radii,-kLinearSlop);
    const Real rotation = sweep.angleRate*((part.position-sweep.origin).length()+part.shape->boundingRadius());
    Real t = 0;
    for (int i=0; i<25; ++i) {
        const auto gap = closestPoints(*fixed.shape,fixed.pose(),*part.shape,sweep.pose(part,t));
        if (gap.coresOverlap || gap.distance <= target+0.25*kLinearSlop) return t > 0 ? t : limit;
        const Real approach = rotation-gap.normal.dot(sweep.delta);
        if (approach <= 0) break;
        t += (gap.distance-target)/approach;
        if (t >= limit) break;
    }
    return limit;
}
} // namespace

// Препятствие — неподвижное тело или, если даны moving, медленное подвижное (за кадр не дальше половины своей меньшей стороны),
// с которым касания ещё нет: оно в позе начала кадра, как цель пули у Box3D. Иначе куб 10 м/с проходит верхний куб стопки за
// кадр насквозь. Касающихся ведёт решатель: ведро, которое тянут вдоль соседнего, путь не укорачивает.
Real ShapePairSearch::sweepFraction(int id, const std::vector<Body>& bodies, Vector3 delta, Quaternion turn, const MovingObstacles& moving) const {
    const Vector3* moves = moving.moves;
    if (m_fixedCount == 0 && !moves) return 1;
    if (turn.w < 0) turn = {-turn.w,-turn.x,-turn.y,-turn.z};
    const Real chord = 2*Vector3{turn.x,turn.y,turn.z}.length();
    if (delta.length()+chord*m_outer[id] <= kSafety*m_firstExtent[id]) return 1;
    const Sweep sweep{bodies[id].position,delta,turn,chord,2*chord/(1+turn.w)};
    Real limit = 1;
    const auto allowed = [&](int other) {
        const int b = m_proxyOwners[other].first;
        if (b == id || isDriven(bodies[b]) || !touches(bodies[b].filter,bodies[id].filter)) return false;
        const auto ordered = std::make_pair(std::min(id,b),std::max(id,b));
        if (!bodies[b].isStatic() && !(moves && moves[b].length() <= kSafety*m_firstExtent[size_t(b)]
                                       && !std::binary_search(moving.touching,moving.touching+moving.touchingCount,ordered))) return false;
        return !std::binary_search(m_jointExcluded.begin(),m_jointExcluded.end(),ordered);
    };
    const bool oneFixed = m_fixedCount == 1, fixedAllowed = oneFixed && allowed(m_fixedIndex);
    if (oneFixed && !fixedAllowed && !moves) return 1;
    for (int k=m_firstProxy[id]; k<m_firstProxy[id+1]; ++k) {
        const Body& part = m_proxies[k];
        if (!part.shape) continue;
        const auto end = sweep.pose(part,1);
        const Real travel = (end.position-part.position).length()+chord*part.boundingRadius();
        if (travel <= kSafety*m_extent[k].inner) continue;
        if (fixedAllowed && !misses(m_fixedBounds,part,sweep,end)) limit = firstHit(m_proxies[m_fixedIndex],part,sweep,limit);
        if (oneFixed && !moves) continue;
        m_tree.query(sweep.bounds(part),[&](int other) {
            if (!(oneFixed && other == m_fixedIndex) && allowed(other)) limit = firstHit(m_proxies[other],part,sweep,limit);
        });
    }
    return limit;
}

// На следующем дискретном поиске быстрое тело получает новую площадку. Импульс
// контакта может погасить перемещение, поэтому эталон проверяет и скорость за dt.
Real ShapePairSearch::finishMotion(int id, const std::vector<Body>& bodies, Vector3 delta, Quaternion turn,
                                 Vector3 velocity, Vector3 omega, Real dt, const MovingObstacles& moving) {
    const Quaternion orientation=bodies[id].orientation;
    const Vector3 extent=m_recycleExtent[id];
    const Real motion=delta.length()+2*angularExtent(orientation.rotateInverse({turn.x,turn.y,turn.z}),extent).length();
    const Real rate=velocity.length()+angularExtent(orientation.rotateInverse(omega),extent).length();
    m_fast[id]=std::max(motion,dt*rate)>kSafety*m_firstExtent[id];
    return m_fast[id] ? sweepFraction(id,bodies,delta,turn,moving) : 1;
}
} // namespace kp
