#pragma once
#include <dynamics/box_step/Lanes.h>
#ifdef __AVX2__
#include <immintrin.h>
#endif
#include <limits>

namespace kp::boxstep {
template<class T> inline T splat(float f);
template<> inline float splat<float>(float f) { return f; }
inline float choose(bool mask, float yes, float no) { return mask ? yes : no; }
inline bool anyLane(bool value) { return value; }
inline unsigned lanesOf(bool value) { return value; } // по биту на полосу
inline float squareRoot(float f) { return rootOf(f); }
#ifdef __AVX2__
using FloatLane8 = float __attribute__((vector_size(32)));
using Mask = int __attribute__((vector_size(32)));
template<> inline FloatLane8 splat<FloatLane8>(float f) { return _mm256_set1_ps(f); }
inline FloatLane8 choose(Mask mask, FloatLane8 yes, FloatLane8 no) {
    return _mm256_blendv_ps(no,yes,_mm256_castsi256_ps((__m256i)mask));
}
inline unsigned lanesOf(Mask mask) { return unsigned(_mm256_movemask_ps(_mm256_castsi256_ps((__m256i)mask))); }
inline bool anyLane(Mask mask) { return lanesOf(mask) != 0; }
inline FloatLane8 squareRoot(FloatLane8 f) { return _mm256_sqrt_ps(f); }
#endif
template<class T> inline T smaller(T a,T b) { return choose(a<b,a,b); }
template<class T> inline T larger(T a,T b) { return choose(a>b,a,b); }

// Обратная величина для положительных аргументов. Остальные полосы дают ноль, как и субнормальные: обратная к ним — бесконечность.
template<class T> inline T inversePositive(T x) {
    const T one = splat<T>(1), zero{};
    const auto valid = x > splat<T>(std::numeric_limits<float>::min());
    return choose(valid, one / choose(valid, x, one), zero);
}

// Первая касательная площадки: нормаль, повёрнутая в плоскости двух осей мира. Вторая — t1 × n.
template<class T> inline Vec<T> tangentOf(Vec<T> n) {
    const T zero{}, half = splat<T>(0.5f);
    const auto steep = (n.x < -half) | (n.x > half);
    const Vec<T> side{choose(steep,n.y,zero),choose(steep,-n.x,n.z),choose(steep,zero,-n.y)};
    return inversePositive(squareRoot(side.dot(side)))*side;
}
inline Vector3 tangentOf(Vector3 n) {
    const Vector3 side = (n.x < -0.5 || n.x > 0.5) ? Vector3{n.y,-n.x,0} : Vector3{0,n.z,-n.y};
    return (1/side.length())*side;
}

} // namespace kp::boxstep
