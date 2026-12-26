#pragma once
// Давление под жёсткой площадкой из четырёх точек законами движения не определено: прибавка (+ − + −) по углам
// не даёт телу ни силы, ни момента. Но трение каждой точки зависит от её давления, и у скользящего с вращением
// тела эта прибавка меняет путь. Из всех раскладок верна самая ровная — та, где такой прибавки нет.

#include "ConeMath.hpp"

#include <algorithm>

namespace kp {

// Прибавка n, от которой телу ни силы, ни момента: Σ n = 0, Σ n y = 0, Σ n z = 0. Её числа — площади
// треугольников из остальных трёх точек, знаки чередуются.
inline Lanes balancedPressure(const ConePatch& patch) {
    const Lanes3 at = toAxes(patch, patch.armA);
    const auto area = [&](int i, int j, int k) {
        return (at.y[j] - at.y[i]) * (at.z[k] - at.z[i]) - (at.z[j] - at.z[i]) * (at.y[k] - at.y[i]);
    };
    return Lanes{area(1, 2, 3), -area(0, 2, 3), area(0, 1, 3), -area(0, 1, 2)};
}

inline bool hasOneNormal(const ConePatch& patch) {
    const Lanes3& normal = patch.axes[0];
    return !any((normal.x != all(normal.x[0])) | (normal.y != all(normal.y[0])) | (normal.z != all(normal.z[0])));
}

// Убирает прибавку из нормальных импульсов — всю или столько, чтобы ни одна точка не потянула тело к опоре.
inline void evenPressure(ConePatch& patch) {
    if (patch.pointCount < 4 || !hasOneNormal(patch)) return;
    const Lanes balanced = balancedPressure(patch);
    const Real squaredLength = sum(balanced * balanced);
    if (!(squaredLength > 0)) return;

    Lanes& pressure = patch.impulse.x;
    const Lanes excess = all(sum(balanced * pressure) / squaredLength) * balanced;
    Real share = 1;
    for (int k = 0; k < 4; ++k)
        if (excess[k] > pressure[k]) share = std::min(share, std::max(pressure[k], Real(0)) / excess[k]);
    pressure -= all(share) * excess;
}

} // namespace kp
