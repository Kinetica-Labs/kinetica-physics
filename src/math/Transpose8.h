// Восемь регистров AVX по восемь чисел — столбцами: r[i][k] → r[k][i]. Так восемь записей
// по восемь чисел, прочитанных подряд, раскладываются по регистрам «одно поле — восемь
// записей» (b3GatherBodies у Box3D): сбор тел решателя пачками (WidePairs.h).

#pragma once

#if defined(__AVX2__)
#include "ForceInline.h"

#include <immintrin.h>

namespace kp::simd {
KP_FORCE_INLINE void transpose(__m256 r[8]) {
    __m256 t[8], u[8];
    for (int i = 0; i < 8; i += 2) {
        t[i] = _mm256_unpacklo_ps(r[i], r[i + 1]);
        t[i + 1] = _mm256_unpackhi_ps(r[i], r[i + 1]);
    }
    for (int i = 0; i < 8; i += 4) {
        u[i] = _mm256_shuffle_ps(t[i], t[i + 2], 0x44);
        u[i + 1] = _mm256_shuffle_ps(t[i], t[i + 2], 0xEE);
        u[i + 2] = _mm256_shuffle_ps(t[i + 1], t[i + 3], 0x44);
        u[i + 3] = _mm256_shuffle_ps(t[i + 1], t[i + 3], 0xEE);
    }
    for (int i = 0; i < 4; ++i) {
        r[i] = _mm256_permute2f128_ps(u[i], u[i + 4], 0x20);
        r[i + 4] = _mm256_permute2f128_ps(u[i], u[i + 4], 0x31);
    }
}
} // namespace kp::simd
#endif
