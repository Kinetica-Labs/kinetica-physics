#pragma once
// Ближайшие точки двух форм движка и расстояние между ними. Сам алгоритм — в Gjk.h.

#include <collision/narrowphase/Gjk.h>
#include <collision/shapes/ConvexShape.h>
#include <math/Transform.h>

#include <limits>

namespace kp {

// Дальше farther точное расстояние не ищется: далёкие пары так отвергаются быстрее.
// cache — откуда начать поиск: ответ прошлого кадра для этой пары.
inline ClosestPoints closestPoints(const ConvexShape& a, const Transform& poseA, const ConvexShape& b,
                                   const Transform& poseB, Real farther = std::numeric_limits<Real>::infinity(),
                                   SimplexCache* cache = nullptr) {
    return closestPointsOf(a.data(), a.coreVertices(), poseA, b.data(), b.coreVertices(), poseB, farther, cache);
}

} // namespace kp
