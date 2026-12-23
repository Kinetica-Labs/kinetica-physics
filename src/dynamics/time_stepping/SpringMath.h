#pragma once
#include <math/Fast.h>
#include <math/Vector3.h>
#include <cstdint>
#ifdef __SSE2__
#include <immintrin.h>
#endif

namespace kp::spring {

// MXCSR принадлежит потоку. За границей прохода возвращаются и режимы, и прежние флаги.
struct FlushDenormals {
#ifdef __SSE2__
    unsigned saved = _mm_getcsr();
    FlushDenormals() { _mm_setcsr(saved | (1u << 15) | (1u << 6)); }
    ~FlushDenormals() { _mm_setcsr(saved); }
#elif defined(__aarch64__)
    std::uint64_t saved;
    FlushDenormals() {
        asm volatile("mrs %0, fpcr" : "=r"(saved));
        asm volatile("msr fpcr, %0" : : "r"(saved | (1ull << 24)));
    }
    ~FlushDenormals() { asm volatile("msr fpcr, %0" : : "r"(saved)); }
#endif
};

template<int Width> struct Lane {
    using Number = Fast;
    using Mask = bool;
};

inline Fast select(bool mask, Fast yes, Fast no) { return mask ? yes : no; }
inline bool any(bool mask) { return mask; }
inline Fast root(Fast x) {
#ifdef __SSE2__
    return _mm_cvtss_f32(_mm_sqrt_ss(_mm_set_ss(x)));
#else
    return rootOf(x);
#endif
}
inline void put(Fast& x, int, Real value) { x = Fast(value); }
inline Fast get(Fast x, int) { return x; }

#ifdef __AVX2__
template<> struct Lane<8> {
    // Выравнивание естественное, 32 байта: StepAllocator выдаёт его сам. С пониженным (aligned(4))
    // clang 14 всё равно копировал пачку командой vmovaps и падал на адресе, выровненном на 4.
    typedef Fast Number __attribute__((vector_size(32)));
    typedef std::int32_t Mask __attribute__((vector_size(32)));
};
using Eight = Lane<8>::Number;
using Mask8 = Lane<8>::Mask;
inline Eight select(Mask8 mask, Eight yes, Eight no) { return mask ? yes : no; }
inline bool any(Mask8 mask) { return _mm256_movemask_ps((__m256)mask) != 0; }
inline Eight root(Eight x) { return _mm256_sqrt_ps(x); }
inline void put(Eight& x, int lane, Real value) { x[lane] = Fast(value); }
inline Fast get(Eight x, int lane) { return x[lane]; }
#endif

template<int W> using Number = typename Lane<W>::Number;

template<int W> struct Vec {
    using T = Number<W>;
    T x, y, z;
    Vec operator+(Vec b) const { return {x+b.x, y+b.y, z+b.z}; }
    Vec operator-(Vec b) const { return {x-b.x, y-b.y, z-b.z}; }
    Vec operator*(T s) const { return {s*x, s*y, s*z}; }
    friend Vec operator*(T s, Vec v) { return v * s; }
    T dot(Vec b) const { return x*b.x + y*b.y + z*b.z; }
    Vec cross(Vec b) const { return {y*b.z-z*b.y, z*b.x-x*b.z, x*b.y-y*b.x}; }
    void set(int lane, Vector3 v) { put(x, lane, v.x), put(y, lane, v.y), put(z, lane, v.z); }
};

template<int W> struct Body {
    Vec<W> v, w;
    Number<W> mass; // 1/кг
    Vec<W> inertia[3]; // строки I⁻¹, 1/(кг·м²)
    Vec<W> spin(Vec<W> torque) const { return {inertia[0].dot(torque), inertia[1].dot(torque), inertia[2].dot(torque)}; }
};

template<int W> struct Point {
    Vec<W> rA, rB;
    Number<W> gap, impulse, lever;
};

} // namespace kp::spring
