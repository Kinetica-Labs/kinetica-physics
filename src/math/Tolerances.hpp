#pragma once
// Допуски, общие для разных частей движка. Погрешность самих чисел — kEpsilon (math_functions.hpp); здесь — то, что
// считается нулём после многих действий или в метрах.

#include "math/math_functions.hpp"

namespace kp {

constexpr Real kCoincident = Real(1e-9);      // м: точки ближе этого — одна, направления между ними нет
constexpr Real kTogether = Real(1e-4);       // м: поверхности, до которых осталось не больше этого, уже встретились
constexpr Real kShallowDepth = Real(1e-3);    // м: бок круглого тела вошёл глубже — ближайшим может быть другой выход
constexpr Real kLeastWeight = Real(1e-10);    // прибавка к весам: их сумма не должна быть нулём
constexpr Real kDependentPivot = Real(1e-14); // доля диагонали: строка с меньшим остатком выражается через прежние

} // namespace kp
