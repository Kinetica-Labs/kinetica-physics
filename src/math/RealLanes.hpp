#pragma once
// Четыре вещественных числа одной командой (AVX2). Без неё компилятор делает то же парами: сложения и
// умножения те же и в том же порядке, слияния их (FMA) нет, и ответ от набора команд не зависит.

#include "math/Matrix3x3.hpp"

#include <algorithm>

#ifdef __AVX2__
#include <immintrin.h>
#elif defined(__SSE2__)
#include <emmintrin.h>
#endif

namespace kp {

// Выравнивание названо явно: у g++ без AVX оно у такого типа 16, а не
// 32, и файлы с разными командами не сошлись бы в укладке полей.
using Lanes = Real __attribute__((vector_size(4 * sizeof(Real)), aligned(4 * sizeof(Real))));
using LaneMask = decltype(Lanes{} < Lanes{});

inline Lanes all(Real value) { return Lanes{value, value, value, value}; }
inline Lanes pick(LaneMask mask, Lanes yes, Lanes no) { return mask ? yes : no; }
inline Lanes larger(Lanes a, Lanes b) { return a > b ? a : b; }
inline Lanes smaller(Lanes a, Lanes b) { return a < b ? a : b; }
inline Real least(Lanes a) { return std::min(std::min(a[0], a[1]), std::min(a[2], a[3])); }
inline Real largest(Lanes a) { return std::max(std::max(a[0], a[1]), std::max(a[2], a[3])); }
inline Real sum(Lanes a) { return (a[0] + a[1]) + (a[2] + a[3]); }
inline bool any(LaneMask mask) {
#ifdef __AVX2__
    return _mm256_movemask_pd(__m256d(mask)) != 0;
#elif defined(__SSE2__)
    __m128i half[2];
    __builtin_memcpy(half, &mask, sizeof half);
    return _mm_movemask_epi8(_mm_or_si128(half[0], half[1])) != 0;
#else
    return (mask[0] | mask[1] | mask[2] | mask[3]) != 0;
#endif
}
inline Lanes root(Lanes a) {
#ifdef __AVX2__
    return Lanes(_mm256_sqrt_pd(__m256d(a)));
#else
    return Lanes{sqrt(a[0]), sqrt(a[1]), sqrt(a[2]), sqrt(a[3])};
#endif
}

// Вектор — в первых трёх числах, четвёртое пустое.
inline Lanes packed(Vector3 v) { return Lanes{v.x, v.y, v.z, 0}; }
inline Vector3 unpacked(Lanes v) { return {v[0], v[1], v[2]}; }

// Три числа на каждой полосе: векторы четырёх точек.
struct Lanes3 {
    Lanes x{}, y{}, z{};
};
// Вектор одной полосы.
inline Vector3 laneOf(const Lanes3& from, int lane) { return {from.x[lane], from.y[lane], from.z[lane]}; }
template<class Vec> void setLane(Lanes3& to, int lane, const Vec& from) {
    to.x[lane] = from.x;
    to.y[lane] = from.y;
    to.z[lane] = from.z;
}

inline Lanes3 operator+(const Lanes3& a, const Lanes3& b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline Lanes3 operator-(const Lanes3& a, const Lanes3& b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline Lanes3 operator*(Lanes s, const Lanes3& a) { return {s * a.x, s * a.y, s * a.z}; }
inline Lanes dot(const Lanes3& a, const Lanes3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline Lanes3 operator-(const Lanes3& a) { return {-a.x, -a.y, -a.z}; }
inline Lanes3 cross(const Lanes3& a, const Lanes3& b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
inline Lanes3 pick(LaneMask mask, const Lanes3& yes, const Lanes3& no) {
    return {pick(mask, yes.x, no.x), pick(mask, yes.y, no.y), pick(mask, yes.z, no.z)};
}

// Суммы по точкам: (Σx, Σy, Σz, Σw).
inline Lanes sums(const Lanes3& a, Lanes w = Lanes{}) {
#ifdef __AVX2__
    const __m256d xy = _mm256_hadd_pd(__m256d(a.x), __m256d(a.y));
    const __m256d zw = _mm256_hadd_pd(__m256d(a.z), __m256d(w));
    return Lanes(_mm256_add_pd(_mm256_permute2f128_pd(xy, zw, 0x20), _mm256_permute2f128_pd(xy, zw, 0x31)));
#else
    return Lanes{sum(a.x), sum(a.y), sum(a.z), sum(w)};
#endif
}

inline Lanes3 wide(const Lanes& v) { return {all(v[0]), all(v[1]), all(v[2])}; } // один вектор на всех полосах

// v.x rows[0] + v.y rows[1] + v.z rows[2]: строка на матрицу; у симметричной — матрица на вектор.
inline Lanes combineRows(const Lanes (&rows)[3], Lanes v) {
    return all(v[0]) * rows[0] + all(v[1]) * rows[1] + all(v[2]) * rows[2];
}

} // namespace kp
