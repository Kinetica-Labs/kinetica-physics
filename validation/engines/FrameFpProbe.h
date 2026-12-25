#pragma once
#include <xmmintrin.h>
#include <chrono>

// Диагностический exe для x86. Статус снимается только вокруг вызова физического шага.
// Управляющие биты и накопленные флаги вызывающего восстанавливаются до печати результата.
class FrameFpProbe {
public:
    explicit FrameFpProbe(bool flush = false) : m_flush(flush) {}
    void begin() {
        m_saved = _mm_getcsr();
        _mm_setcsr((m_saved & ~0x3Fu) | (m_flush ? 0x8040u : 0u));
        m_start = Clock::now();
    }
    unsigned finish() {
        const auto end = Clock::now();
        const unsigned status = _mm_getcsr();
        _mm_setcsr(m_saved);
        m_ms = std::chrono::duration<double,std::milli>(end-m_start).count();
        return status;
    }
    double milliseconds() const { return m_ms; }
private:
    using Clock = std::chrono::steady_clock;
    Clock::time_point m_start;
    double m_ms = 0;
    bool m_flush;
    unsigned m_saved = 0;
};
