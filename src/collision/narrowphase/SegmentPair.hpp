#pragma once
// Ближайшие места двух отрезков — осей капсул и цилиндров, ребра рельефа. Отрезок задан серединой и половиной
// длины: a + s·u и b + t·v, где s и t — от −1 до 1.

#include "math/Vector3.hpp"

#include <algorithm>

namespace kp {

class SegmentPair {
public:
    // alongA, alongB — половины отрезков (u и v), between — от середины b к середине a (a − b).
    SegmentPair(Vector3 alongA, Vector3 alongB, Vector3 between)
        : m_alongA(alongA),
          m_alongB(alongB),
          m_between(between),
          m_squareA(alongA.dot(alongA)),
          m_squareB(alongB.dot(alongB)),
          m_alignment(alongA.dot(alongB)),
          m_betweenOnA(alongA.dot(between)),
          m_betweenOnB(alongB.dot(between)) {}

    static Real clampToUnit(Real s) { return std::min(Real(1), std::max(Real(-1), s)); }

    // Ближайшее к точке s отрезка a место на отрезке b; у отрезка нулевой длины — середина.
    Real parameterOnB(Real s) const {
        return m_squareB > 0 ? clampToUnit((m_alignment * s + m_betweenOnB) / m_squareB) : 0;
    }
    // Ближайшее к точке t отрезка b место на отрезке a.
    Real parameterOnA(Real t) const {
        return m_squareA > 0 ? clampToUnit((m_alignment * t - m_betweenOnA) / m_squareA) : 0;
    }

    // Место s на отрезке a в паре ближайших точек (Ericson, «Real-Time Collision Detection», 5.1.9). Берётся пара
    // на прямых, зажатая в отрезок a; к ней — ближайшее место на b, зажатое в b; к нему — снова место на a.
    // У параллельных отрезков пара любая.
    Real closestParameter() const {
        constexpr Real kParallel = Real(1e-12); // квадрат синуса угла между отрезками, меньше которого они параллельны
        const Real denominator = m_squareA * m_squareB - m_alignment * m_alignment;
        const bool isParallel = !(denominator > kParallel * m_squareA * m_squareB);
        const Real onLines = isParallel
                                 ? 0
                                 : clampToUnit((m_alignment * m_betweenOnB - m_squareB * m_betweenOnA) / denominator);
        return parameterOnA(parameterOnB(onLines));
    }

    // Вектор от точки s отрезка a до ближайшей к ней точки отрезка b.
    Vector3 vectorToB(Real s) const { return parameterOnB(s) * m_alongB - m_between - s * m_alongA; }

private:
    Vector3 m_alongA, m_alongB, m_between;
    Real m_squareA, m_squareB;       // квадраты длин половин
    Real m_alignment;                // alongA · alongB
    Real m_betweenOnA, m_betweenOnB; // between · alongA и between · alongB
};

} // namespace kp
