#pragma once
// Опыт P10 в копии Recycle.cpp. Только стенд с AVX2 и четырьмя точками.
#include <dynamics/box_step/BoxStep.h>
#include <immintrin.h>

namespace kp::boxstep {
#pragma GCC push_options
#pragma GCC target("avx2")
struct FourPoints {
    __m256d x,y,z;
};

inline FourPoints loadPoints(const std::array<Vector3,4>& v) {
    return {_mm256_setr_pd(v[0].x,v[1].x,v[2].x,v[3].x),
            _mm256_setr_pd(v[0].y,v[1].y,v[2].y,v[3].y),
            _mm256_setr_pd(v[0].z,v[1].z,v[2].z,v[3].z)};
}

inline FourPoints turned(Quaternion q,FourPoints v) {
    const auto x=_mm256_set1_pd(q.x),y=_mm256_set1_pd(q.y),z=_mm256_set1_pd(q.z),w=_mm256_set1_pd(q.w);
    const auto two=_mm256_set1_pd(2);
    const FourPoints t{two*(y*v.z-z*v.y),two*(z*v.x-x*v.z),two*(x*v.y-y*v.x)};
    return {v.x+w*t.x+(y*t.z-z*t.y),v.y+w*t.y+(z*t.x-x*t.z),v.z+w*t.z+(x*t.y-y*t.x)};
}

// Мировая проекция изменения разности плеч, м.
inline Real fourGaps(const ManifoldAnchors& e,Quaternion qa,Quaternion qb,Vector3 dc,std::array<Real,4>& gaps) {
    const auto a=turned(qa,loadPoints(e.a)), b=turned(qb,loadPoints(e.b));
    const auto x=(_mm256_set1_pd(dc.x)+(b.x-a.x))*_mm256_set1_pd(e.normal.x);
    const auto y=(_mm256_set1_pd(dc.y)+(b.y-a.y))*_mm256_set1_pd(e.normal.y);
    const auto z=(_mm256_set1_pd(dc.z)+(b.z-a.z))*_mm256_set1_pd(e.normal.z);
    const auto previous=_mm256_cvtps_pd(_mm_loadu_ps(e.gap.data()));
    _mm256_storeu_pd(gaps.data(),previous+(x+y+z));
    return std::min(std::min(std::min(gaps[0],gaps[1]),gaps[2]),gaps[3]);
}
#pragma GCC pop_options
} // namespace kp::boxstep
