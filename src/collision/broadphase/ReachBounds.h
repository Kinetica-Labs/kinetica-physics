#pragma once
// Брусок досягаемости тела — общий для поиска пар (PairFinder) и видеокарты (gpu/).
//
// Точные габариты формы вдоль осей мира, увеличенные на путь, который любая точка тела может пройти за h, на
// полосу касания contactDistance и на запас slack. Если бруски двух тел не пересеклись, тела за это время не
// сблизятся до касания. Габарит вдоль оси — опорная точка ядра в этом направлении плюс скругление radius;
// support(d) — опорная точка ядра в осях формы, fastest — наибольшая скорость точки тела, м/с.

#include <collision/broadphase/Bounds.h>
#include <math/Quaternion.h>

namespace kp {

template<class Support> Bounds reachBoundsOf(Vector3 position, const Quaternion& orientation, Real radius,
                                             const Support& support, Real fastest, Vector3 gravity, Real h,
                                             Real contactDistance, Real slack) {
    const auto extent = [&](Vector3 axis) {
        const Vector3 local = orientation.rotateInverse(axis);
        return local.dot(support(local)) + radius;
    };
    const Real reach = (fastest + gravity.length() * h) * h + contactDistance + slack;
    const Vector3 grow{reach, reach, reach};
    return {position - Vector3{extent({-1, 0, 0}), extent({0, -1, 0}), extent({0, 0, -1})} - grow,
            position + Vector3{extent({1, 0, 0}), extent({0, 1, 0}), extent({0, 0, 1})} + grow};
}

} // namespace kp
