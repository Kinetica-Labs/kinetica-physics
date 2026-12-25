#pragma once
// Брусок со сторонами вдоль осей мира — простые данные: им пользуются и дерево брусков (DynamicTree), и
// видеокарта (gpu/).

#include <math/Vector3.h>

namespace kp {

struct Bounds {
    Vector3 lower, upper;
};

inline Bounds enclosing(const Bounds& a, const Bounds& b) {
    return {{a.lower.x < b.lower.x ? a.lower.x : b.lower.x, a.lower.y < b.lower.y ? a.lower.y : b.lower.y,
             a.lower.z < b.lower.z ? a.lower.z : b.lower.z},
            {a.upper.x > b.upper.x ? a.upper.x : b.upper.x, a.upper.y > b.upper.y ? a.upper.y : b.upper.y,
             a.upper.z > b.upper.z ? a.upper.z : b.upper.z}};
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
