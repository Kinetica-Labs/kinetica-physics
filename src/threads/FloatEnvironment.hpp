#pragma once
// Режим арифметики процессора на время кадра. Субнормальные float (меньше 2^-126 по модулю) становятся нулём:
// иначе каждое действие с ними стоит сотню тактов. Режим — слово управления процессора (MXCSR на x86, FPCR и
// FPSR на ARM64), и у каждого потока оно своё. Поэтому потоки пула берут режим вызывающего (runOnWorkers,
// runOnPool), а наблюдатель кадра на время своих вызовов получает обратно режим, в котором вызывающий
// позвал шаг (ObserverFloatMode.hpp).

#include <cstdint>
#if defined(__SSE2__) || defined(_M_X64)
#include <xmmintrin.h>
#endif

namespace kp {

// Слово управления вызывающего потока: control — MXCSR или FPCR, flags — FPSR (только ARM64).
struct FloatControl {
    std::uint64_t control = 0;
    std::uint64_t flags = 0;

    static FloatControl read() {
#if defined(__SSE2__) || defined(_M_X64)
        return {_mm_getcsr(), 0};
#elif defined(__aarch64__) && (defined(__GNUC__) || defined(__clang__))
        FloatControl current;
        asm volatile("mrs %0, fpcr" : "=r"(current.control));
        asm volatile("mrs %0, fpsr" : "=r"(current.flags));
        return current;
#else
        return {};
#endif
    }

    // То же слово с обнулением субнормальных: на x86 флаги FTZ (результат) и DAZ (вход), на ARM64 флаг FZ.
    FloatControl withFlushToZero() const {
        auto next = *this;
#if defined(__SSE2__) || defined(_M_X64)
        constexpr unsigned kFlushAndDenormalsAreZero = 0x8040u; // MXCSR.FTZ и DAZ
        next.control |= kFlushAndDenormalsAreZero;
#elif defined(__aarch64__) && (defined(__GNUC__) || defined(__clang__))
        next.control |= 1u << 24; // FPCR.FZ
#endif
        return next;
    }

    void write() const {
#if defined(__SSE2__) || defined(_M_X64)
        _mm_setcsr(static_cast<unsigned>(control));
#elif defined(__aarch64__) && (defined(__GNUC__) || defined(__clang__))
        asm volatile("msr fpcr, %0" ::"r"(control) : "memory");
        asm volatile("msr fpsr, %0" ::"r"(flags) : "memory");
#endif
    }
};

// Ставит режим на время жизни объекта и возвращает прежний.
class ScopedFloatControl {
public:
    explicit ScopedFloatControl(FloatControl next) : m_previous(FloatControl::read()) { next.write(); }
    ~ScopedFloatControl() { m_previous.write(); }
    ScopedFloatControl(const ScopedFloatControl&) = delete;
    ScopedFloatControl& operator=(const ScopedFloatControl&) = delete;
    FloatControl previous() const { return m_previous; }

private:
    FloatControl m_previous;
};

} // namespace kp
