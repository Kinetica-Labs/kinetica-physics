#pragma once
#include "ContactData.h"
#ifdef __AVX2__
#include <immintrin.h>
#endif

namespace kp::boxstep {
template<class T> inline T splat(float f);
template<> inline float splat<float>(float f) { return f; }
inline float choose(bool mask, float yes, float no) { return mask ? yes : no; }
inline float squareRoot(float f) { return rootOf(f); }
#ifdef __AVX2__
using Eight = float __attribute__((vector_size(32)));
using Mask = int __attribute__((vector_size(32)));
template<> inline Eight splat<Eight>(float f) { return _mm256_set1_ps(f); }
inline Eight choose(Mask mask, Eight yes, Eight no) {
    return _mm256_blendv_ps(no,yes,_mm256_castsi256_ps((__m256i)mask));
}
inline Eight squareRoot(Eight f) { return _mm256_sqrt_ps(f); }
#endif
template<class T> inline T smaller(T a,T b) { return choose(a<b,a,b); }
template<class T> inline T larger(T a,T b) { return choose(a>b,a,b); }

} // namespace kp::boxstep
