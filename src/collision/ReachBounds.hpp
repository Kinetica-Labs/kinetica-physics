#pragma once
// Брусок досягаемости тела: габариты формы вдоль осей мира, увеличенные во все стороны на reach — путь, который любая
// точка тела может пройти за шаг, вместе с полосой касания. Если бруски двух тел не пересеклись, тела за это время не
// сблизятся до касания.

#include "collision/Bounds.hpp"
#include "math/Quaternion.hpp"

namespace kp {

// support(d) — самая далёкая вдоль d точка ядра, в осях формы; radius — скругление ядра.
template<class Support>
Bounds reachBoundsOf(Vector3 position, const Quaternion& orientation, const Support& support, Real radius, Real reach) {
    const auto extent = [&](Vector3 axis) {
        const Vector3 local = orientation.rotateInverse(axis);
        return local.dot(support(local)) + radius;
    };
    const Vector3 grow{reach, reach, reach};
    return {position - Vector3{extent({-1, 0, 0}), extent({0, -1, 0}), extent({0, 0, -1})} - grow,
            position + Vector3{extent({1, 0, 0}), extent({0, 1, 0}), extent({0, 0, 1})} + grow};
}

} // namespace kp
