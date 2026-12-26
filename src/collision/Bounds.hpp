#pragma once
// Брусок со сторонами вдоль осей мира — простые данные для дерева брусков (DynamicTree).

#include "math/Vector3.hpp"

#include <vector>

namespace kp {

struct Bounds {
    Vector3 lower, upper;
};

inline Bounds enclosing(const Bounds& a, const Bounds& b) {
    return {smaller(a.lower, b.lower), larger(a.upper, b.upper)};
}

// Наименьший брусок, в котором лежат все точки; точек не меньше одной.
inline Bounds boundsOf(const std::vector<Vector3>& points) {
    Bounds bounds{points[0], points[0]};
    for (const Vector3 point : points) bounds = enclosing(bounds, {point, point});
    return bounds;
}

// Касание гранями считается пересечением.
inline bool overlapping(const Bounds& a, const Bounds& b) {
    return a.lower.x <= b.upper.x && b.lower.x <= a.upper.x && a.lower.y <= b.upper.y && b.lower.y <= a.upper.y &&
           a.lower.z <= b.upper.z && b.lower.z <= a.upper.z;
}

inline Real surfaceArea(const Bounds& b) {
    const Vector3 d = b.upper - b.lower;
    return 2 * (d.x * d.y + d.y * d.z + d.z * d.x);
}

} // namespace kp
