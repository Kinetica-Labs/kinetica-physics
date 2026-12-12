#pragma once
#include <xmmintrin.h>
#include <chrono>

// Диагностический exe для x86. Статус снимается только вокруг вызова физического шага.
// Управляющие биты и накопленные флаги вызывающего восстанавливаются до печати результата.
class FrameFpProbe {
public:
    explicit FrameFpProbe(bool flush = false) : flush_(flush) {}
    void begin() {
        saved_ = _mm_getcsr();
        _mm_setcsr((saved_ & ~0x3Fu) | (flush_ ? 0x8040u : 0u));
        start_ = Clock::now();
    }
    unsigned finish() {
        const auto end = Clock::now();
        const unsigned status = _mm_getcsr();
        _mm_setcsr(saved_);
        ms_ = std::chrono::duration<double,std::milli>(end-start_).count();
        return status;
    }
    double milliseconds() const { return ms_; }
private:
    using Clock = std::chrono::steady_clock;
    Clock::time_point start_;
    double ms_ = 0;
    bool flush_;
    unsigned saved_ = 0;
};
