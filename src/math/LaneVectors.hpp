#pragma once
// Векторы, симметричные матрицы и повороты, записанные один раз для T = float (одно тело или касание) и
// T = FloatLane8 (восемь сразу, полосы AVX2): основной шаг считает по одним формулам и так, и так. Операции
// над самими полосами — в FloatLanes.hpp; четыре Real одной командой для точных вычислений — в RealLanes.hpp.

#include "math/Matrix3x3.hpp"
#include "math/Quaternion.hpp"
#include "math/Vector3.hpp"

namespace kp {

template<class T> struct LaneVector {
    T x{}, y{}, z{};
    T dot(LaneVector b) const { return x * b.x + y * b.y + z * b.z; }
    LaneVector cross(LaneVector b) const { return {y * b.z - z * b.y, z * b.x - x * b.z, x * b.y - y * b.x}; }
};

template<class T> inline LaneVector<T> operator+(LaneVector<T> a, LaneVector<T> b) {
    return {a.x + b.x, a.y + b.y, a.z + b.z};
}
template<class T> inline LaneVector<T> operator-(LaneVector<T> a, LaneVector<T> b) {
    return {a.x - b.x, a.y - b.y, a.z - b.z};
}
template<class T> inline LaneVector<T> operator*(T s, LaneVector<T> a) { return {s * a.x, s * a.y, s * a.z}; }
template<class T> inline LaneVector<T> operator*(LaneVector<T> v, float s) { return {v.x * s, v.y * s, v.z * s}; }

// Симметричная матрица 3 × 3 (тензор инерции): хранятся шесть чисел верхнего треугольника.
template<class T> struct Symmetric {
    T xx{}, xy{}, xz{}, yy{}, yz{}, zz{};
    LaneVector<T> apply(LaneVector<T> v) const {
        return {xx * v.x + xy * v.y + xz * v.z, xy * v.x + yy * v.y + yz * v.z, xz * v.x + yz * v.y + zz * v.z};
    }
};

// Единичный кватернион q = (vectorPart, scalarPart).
template<class T> struct Rotation {
    LaneVector<T> vectorPart{};
    T scalarPart{};
    // q⁻¹ u q: u + 2 (v × (v × u) − s (v × u)), где v — vectorPart, s — scalarPart.
    LaneVector<T> rotateInverse(LaneVector<T> u) const {
        const auto t = vectorPart.cross(u);
        const auto d = vectorPart.cross(t) - scalarPart * t;
        return u + (d + d);
    }
    // q u q⁻¹: то же с обратным знаком vectorPart.
    LaneVector<T> rotate(LaneVector<T> u) const {
        return Rotation<T>{{-vectorPart.x, -vectorPart.y, -vectorPart.z}, scalarPart}.rotateInverse(u);
    }
};

using Float3 = LaneVector<float>;

inline Float3 toFloat(Vector3 v) { return {float(v.x), float(v.y), float(v.z)}; }
inline Rotation<float> toFloat(Quaternion q) { return {{float(q.x), float(q.y), float(q.z)}, float(q.w)}; }
inline Symmetric<float> toFloat(const Matrix3x3& m) {
    return {float(m.rows[0].x), float(m.rows[0].y), float(m.rows[0].z),
            float(m.rows[1].y), float(m.rows[1].z), float(m.rows[2].z)};
}
inline Vector3 toReal(Float3 v) { return {v.x, v.y, v.z}; }
inline Matrix3x3 toReal(const Symmetric<float>& s) {
    return {{{s.xx, s.xy, s.xz}, {s.xy, s.yy, s.yz}, {s.xz, s.yz, s.zz}}};
}

// 1 / x для положительного x, иначе 0.
inline float reciprocal(float x) { return x > 0 ? 1.0f / x : 0.0f; }
inline float length(Float3 v) { return rootOf(v.dot(v)); }
inline Float3 unit(Float3 v) { return reciprocal(length(v)) * v; }

} // namespace kp
