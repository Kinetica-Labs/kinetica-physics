#pragma once
// Операции над полосами, записанные одинаково для одного float и для восьми полос FloatLane8: число
// во все полосы, выбор по маске, меньшее и большее, корень, обратная величина, касательная площадки.
// Дополняют векторы LaneVectors.hpp, и формулы решателя пишутся один раз для обоих случаев.

#include "LaneVectors.hpp"
#ifdef __AVX2__
#include <immintrin.h>
#endif
#include <limits>

namespace kp {

// Одно число: «полоса» одна, маска — bool.
template<class T> inline T splat(float f);
template<> inline float splat<float>(float f) { return f; }
inline float select(bool mask, float yes, float no) { return mask ? yes : no; }
inline bool anyLane(bool value) { return value; }
inline unsigned lanesOf(bool value) { return value; } // по биту на полосу
inline float squareRoot(float f) { return rootOf(f); }

// Восемь полос идут одной командой AVX2, на ARM — двумя командами NEON, и ответ один. На x86 их видят только файлы,
// собранные с AVX2; есть ли эти команды у процессора, говорит cpuHasWideLanes.
#if defined(__AVX2__) || !defined(__x86_64__)
// FloatMask8 — результат сравнения, в полосе все биты нули или единицы.
using FloatLane8 = float __attribute__((vector_size(32)));
using FloatMask8 = int __attribute__((vector_size(32)));
template<> inline FloatLane8 splat<FloatLane8>(float f) { return FloatLane8{f, f, f, f, f, f, f, f}; }
inline FloatLane8 select(FloatMask8 mask, FloatLane8 yes, FloatLane8 no) { return mask ? yes : no; }
inline unsigned lanesOf(FloatMask8 mask) {
#ifdef __AVX2__
    return unsigned(_mm256_movemask_ps(_mm256_castsi256_ps((__m256i)mask)));
#else
    unsigned lanes = 0;
    for (int k = 0; k < 8; ++k) lanes |= unsigned(mask[k] & 1) << k;
    return lanes;
#endif
}
inline bool anyLane(FloatMask8 mask) { return lanesOf(mask) != 0; }
inline FloatLane8 squareRoot(FloatLane8 f) {
#ifdef __AVX2__
    return _mm256_sqrt_ps(f);
#else
    for (int k = 0; k < 8; ++k) f[k] = rootOf(f[k]);
    return f;
#endif
}
#endif

inline bool cpuHasWideLanes() {
#ifdef __x86_64__
    return __builtin_cpu_supports("avx2");
#else
    return true;
#endif
}

template<class T> inline T smaller(T a, T b) { return select(a < b, a, b); }
template<class T> inline T larger(T a, T b) { return select(a > b, a, b); }

// 1 / x для x больше наименьшего нормального float. В остальных полосах — ноль: у отрицательных обратная
// величина не годится, а у нуля и субнормальных она бесконечна или может переполниться.
template<class T> inline T inversePositive(T x) {
    const T one = splat<T>(1);
    const T zero{};
    const auto valid = x > splat<T>(std::numeric_limits<float>::min());
    return select(valid, one / select(valid, x, one), zero);
}

// Обратная к симметричной матрице; у вырожденной — ноль.
template<class T> Symmetric<T> inverse(const Symmetric<T>& m) {
    const T cofactorXX = m.yy * m.zz - m.yz * m.yz;
    const T cofactorXY = m.xz * m.yz - m.xy * m.zz;
    const T cofactorXZ = m.xy * m.yz - m.xz * m.yy;
    const T inverseDeterminant = inversePositive(m.xx * cofactorXX + m.xy * cofactorXY + m.xz * cofactorXZ);
    return {inverseDeterminant * cofactorXX,
            inverseDeterminant * cofactorXY,
            inverseDeterminant * cofactorXZ,
            inverseDeterminant * (m.xx * m.zz - m.xz * m.xz),
            inverseDeterminant * (m.xy * m.xz - m.xx * m.yz),
            inverseDeterminant * (m.xx * m.yy - m.xy * m.xy)};
}

// Первая касательная t1 площадки с единичной нормалью n, длины 1. Если |n.x| > ½, нормаль поворачивается на
// прямой угол в плоскости xy, иначе в плоскости yz: до нормировки длина не меньше ½. Вторая касательная — t1 × n.
template<class T> inline LaneVector<T> tangentOf(LaneVector<T> n) {
    const T zero{};
    const T half = splat<T>(0.5f);
    const auto steep = (n.x < -half) | (n.x > half);
    const LaneVector<T> side{select(steep, n.y, zero), select(steep, -n.x, n.z), select(steep, zero, -n.y)};
    return inversePositive(squareRoot(side.dot(side))) * side;
}

inline Vector3 tangentOf(Vector3 n) {
    const Vector3 side = (n.x < -0.5 || n.x > 0.5) ? Vector3{n.y, -n.x, 0} : Vector3{0, n.z, -n.y};
    return (1 / side.length()) * side;
}

} // namespace kp
