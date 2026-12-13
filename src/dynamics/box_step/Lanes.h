#pragma once
// Векторы для решателя M: одни и те же формулы считают одно тело (T = float) и восемь сразу (T = FloatLane8, AVX2).

#include <math/Vector3.h>
#include <math/Quaternion.h>

namespace kp::boxstep {

template<class T> struct Vec {
    T x{}, y{}, z{};
    T dot(Vec b) const { return x*b.x + y*b.y + z*b.z; }
    Vec cross(Vec b) const { return {y*b.z-z*b.y, z*b.x-x*b.z, x*b.y-y*b.x}; }
};
template<class T> inline Vec<T> operator+(Vec<T> a, Vec<T> b) { return {a.x+b.x, a.y+b.y, a.z+b.z}; }
template<class T> inline Vec<T> operator-(Vec<T> a, Vec<T> b) { return {a.x-b.x, a.y-b.y, a.z-b.z}; }
template<class T> inline Vec<T> operator*(T s, Vec<T> a) { return {s*a.x, s*a.y, s*a.z}; }

template<class T> struct Symmetric {
    T xx{}, xy{}, xz{}, yy{}, yz{}, zz{};
    Vec<T> apply(Vec<T> v) const {
        return {xx*v.x+xy*v.y+xz*v.z, xy*v.x+yy*v.y+yz*v.z, xz*v.x+yz*v.y+zz*v.z};
    }
};
template<class T> struct Rotation {
    Vec<T> v{};
    T w{};
    Vec<T> inverse(Vec<T> u) const {
        const auto t = v.cross(u);
        const auto d = v.cross(t) - w*t;
        return u + (d+d);
    }
    Vec<T> rotate(Vec<T> u) const { return Rotation<T>{{-v.x,-v.y,-v.z},w}.inverse(u); }
};
template<class T> inline Vec<T> operator*(Vec<T> v, float s) { return {v.x*s, v.y*s, v.z*s}; }

using F3 = Vec<float>;
inline F3 narrow(Vector3 v) { return {float(v.x), float(v.y), float(v.z)}; }
inline Rotation<float> narrow(Quaternion q) { return {{float(q.x), float(q.y), float(q.z)}, float(q.w)}; }
inline Vector3 real(F3 v) { return {v.x, v.y, v.z}; }
inline float reciprocal(float x) { return x > 0 ? 1.0f/x : 0.0f; }
inline float length(F3 v) { return rootOf(v.dot(v)); }
inline F3 unit(F3 v) { return reciprocal(length(v))*v; }

} // namespace kp::boxstep
