#include "math/Quaternion.hpp"

namespace kp {

// Элементы матрицы поворота — столбцы x, y, z. След 1 + 2 cos θ; при следе меньше нуля делитель берётся от
// наибольшего диагонального элемента.
Quaternion Quaternion::fromAxes(Vector3 x, Vector3 y, Vector3 z) {
    const Real trace = x.x + y.y + z.z;
    if (trace > 0) {
        const Real s = 2 * sqrt(1 + trace);
        return {s / 4, (y.z - z.y) / s, (z.x - x.z) / s, (x.y - y.x) / s};
    }
    if (x.x > y.y && x.x > z.z) {
        const Real s = 2 * sqrt(1 + x.x - y.y - z.z);
        return {(y.z - z.y) / s, s / 4, (y.x + x.y) / s, (z.x + x.z) / s};
    }
    if (y.y > z.z) {
        const Real s = 2 * sqrt(1 + y.y - x.x - z.z);
        return {(z.x - x.z) / s, (y.x + x.y) / s, s / 4, (z.y + y.z) / s};
    }
    const Real s = 2 * sqrt(1 + z.z - x.x - y.y);
    return {(x.y - y.x) / s, (z.x + x.z) / s, (z.y + y.z) / s, s / 4};
}

Quaternion Quaternion::between(Vector3 from, Vector3 to) {
    constexpr Real kOppositeCosine = Real(-0.999999);
    const Real cosine = from.dot(to);
    if (cosine >= kOppositeCosine) {
        const Vector3 axis = from.cross(to);
        return Quaternion{1 + cosine, axis.x, axis.y, axis.z}.unit();
    }
    // Векторы противоположны: пол-оборота вокруг любой поперечной оси.
    const Vector3 aside = abs(from.x) < Real(0.9) ? Vector3{1, 0, 0} : Vector3{0, 1, 0};
    const Vector3 axis = from.cross(aside);
    return Quaternion{0, axis.x, axis.y, axis.z}.unit();
}

} // namespace kp
