#pragma once
#include <math/Vector3.h>

#include <algorithm>

namespace kp::boxstep {

// Два отрезка: a + s·u и b + t·v, s и t от −1 до 1.
struct Segments {
    Vector3 u, v, r; // r = a − b
    Real uu, vv, uv, ur, vr;
    Segments(Vector3 alongA, Vector3 alongB, Vector3 between) : u(alongA), v(alongB), r(between), uu(u.dot(u)), vv(v.dot(v)), uv(u.dot(v)), ur(u.dot(r)), vr(v.dot(r)) {}
    static Real unit(Real s) { return std::min(Real(1), std::max(Real(-1), s)); }
    Real onB(Real s) const { return vv > 0 ? unit((uv * s + vr) / vv) : 0; } // ближайшее к точке s
    Real onA(Real t) const { return uu > 0 ? unit((uv * t - ur) / uu) : 0; }
    // Место ближайших точек на отрезке a (Ericson, «Real-Time Collision Detection», 5.1.9); у параллельных — любое.
    Real nearest() const
    {
        constexpr Real kParallel = Real(1e-12); // sin²
        const Real square = uu * vv - uv * uv;
        return onA(onB(square > kParallel * uu * vv ? unit((uv * vr - vv * ur) / square) : 0));
    }
    Vector3 across(Real s) const { return onB(s) * v - r - s * u; } // от точки s до ближайшей на b
};

} // namespace kp::boxstep
