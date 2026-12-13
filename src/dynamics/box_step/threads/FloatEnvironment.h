#pragma once
#include <cstdint>
#include <dynamics/StepStage.h>
#if defined(__SSE2__) || defined(_M_X64)
#include <xmmintrin.h>
#endif

namespace kp::boxstep {
// Потеря абсолютной величины меньше 2^-126 при переводе субнормального float в ноль.
// Управление процессором принадлежит вызывающей нити, в том числе внутри наблюдателя.
struct FloatControl {
    std::uint64_t control = 0, flags = 0;
    static FloatControl read() {
#if defined(__SSE2__) || defined(_M_X64)
        return {_mm_getcsr(),0};
#elif defined(__aarch64__) && (defined(__GNUC__) || defined(__clang__))
        FloatControl r;
        asm volatile("mrs %0, fpcr" : "=r"(r.control));
        asm volatile("mrs %0, fpsr" : "=r"(r.flags));
        return r;
#else
        return {};
#endif
    }
    FloatControl flush() const {
        auto next = *this;
#if defined(__SSE2__) || defined(_M_X64)
        next.control |= 0x8040u; // MXCSR.FTZ и DAZ
#elif defined(__aarch64__) && (defined(__GNUC__) || defined(__clang__))
        next.control |= 1u << 24; // FPCR.FZ
#endif
        return next;
    }
    void write() const {
#if defined(__SSE2__) || defined(_M_X64)
        _mm_setcsr(static_cast<unsigned>(control));
#elif defined(__aarch64__) && (defined(__GNUC__) || defined(__clang__))
        asm volatile("msr fpcr, %0" :: "r"(control) : "memory");
        asm volatile("msr fpsr, %0" :: "r"(flags) : "memory");
#endif
    }
};
class ScopedFloatControl {
public:
    explicit ScopedFloatControl(FloatControl next) : m_previous(FloatControl::read()) { next.write(); }
    ~ScopedFloatControl() { m_previous.write(); }
    ScopedFloatControl(const ScopedFloatControl&) = delete;
    ScopedFloatControl& operator=(const ScopedFloatControl&) = delete;
    StageObserver external(const StageObserver& observer) const {
        if (!observer) return {};
        return [this,&observer](StepStage stage) {
            const ScopedFloatControl outside(m_previous);
            observer(stage);
        };
    }
private:
    FloatControl m_previous;
};
} // namespace kp::boxstep
