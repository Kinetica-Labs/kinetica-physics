#pragma once
#include "ContactConstraint.h"
#ifdef __AVX2__
#include <immintrin.h>
#endif

namespace kp::boxstep {
template<class T> inline T splat(float f);
template<> inline float splat<float>(float f) { return f; }
inline float choose(bool mask, float yes, float no) { return mask ? yes : no; }
inline bool anyLane(bool value) { return value; }
inline float squareRoot(float f) { return rootOf(f); }
#ifdef __AVX2__
using FloatLane8 = float __attribute__((vector_size(32)));
using Mask = int __attribute__((vector_size(32)));
template<> inline FloatLane8 splat<FloatLane8>(float f) { return _mm256_set1_ps(f); }
inline FloatLane8 choose(Mask mask, FloatLane8 yes, FloatLane8 no) {
    return _mm256_blendv_ps(no,yes,_mm256_castsi256_ps((__m256i)mask));
}
inline bool anyLane(Mask mask) { return _mm256_movemask_ps(_mm256_castsi256_ps((__m256i)mask)) != 0; }
inline FloatLane8 squareRoot(FloatLane8 f) { return _mm256_sqrt_ps(f); }
#endif
template<class T> inline T smaller(T a,T b) { return choose(a<b,a,b); }
template<class T> inline T larger(T a,T b) { return choose(a>b,a,b); }

// Обратная величина для положительных аргументов. Остальные полосы дают ноль.
template<class T> inline T inversePositive(T x) {
    const T one = splat<T>(1), zero{};
    const auto valid = x > zero;
    return choose(valid, one / choose(valid, x, one), zero);
}

} // namespace kp::boxstep
