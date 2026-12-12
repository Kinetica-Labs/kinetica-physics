#pragma once
#include "SpringMath.h"
#include <math/Transpose8.h>
#include <cstring>

namespace kp {

// Шесть компонент и два запасных места для чтения ровно восьми чисел за раз.
struct SpringVelocity {
    spring::Vec<1> v, w;
    Fast padding[2]{};
};

namespace spring {

inline void gather(Body<1>& body, const SpringVelocity* speeds, const size_t* ids) {
    body.v = speeds[*ids].v, body.w = speeds[*ids].w;
}

inline void scatter(SpringVelocity* speeds, const size_t* ids, const Body<1>& body) {
    if (body.mass != 0) speeds[*ids] = {body.v, body.w};
}

#ifdef __AVX2__
// Транспонирование, как в gpu/host/WidePairs.h. Вход и выход в одной и той же нумерации полос.
static_assert(sizeof(SpringVelocity) == 8 * sizeof(Fast));

inline void gather(Body<8>& body, const SpringVelocity* speeds, const size_t* ids) {
    __m256 rows[8];
    for (int i = 0; i < 8; ++i) std::memcpy(&rows[i], &speeds[ids[i]], sizeof(rows[i]));
    simd::transpose(rows);
    body.v = {rows[0], rows[1], rows[2]}, body.w = {rows[3], rows[4], rows[5]};
}

inline void scatter(SpringVelocity* speeds, const size_t* ids, const Body<8>& body) {
    __m256 rows[8] = {body.v.x, body.v.y, body.v.z, body.w.x, body.w.y, body.w.z, {}, {}};
    simd::transpose(rows);
    for (int i = 0; i < 8; ++i)
        if (body.mass[i] != 0) std::memcpy(static_cast<void*>(&speeds[ids[i]]), &rows[i], sizeof(rows[i]));
}
#endif
} // namespace spring
} // namespace kp
