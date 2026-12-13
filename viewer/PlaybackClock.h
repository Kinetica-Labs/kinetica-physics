#pragma once
#include <algorithm>

// Шаг мира фиксирован. Частота экрана определяет только число перерисовок.
class PlaybackClock {
public:
    PlaybackClock(double now, double step) : m_previous(now), m_step(step) {}

    int steps(double now, bool paused, bool singleStep, bool recording) {
        const double elapsed = now - m_previous;
        m_previous = now;
        if (paused || recording) {
            m_pending = 0;
            return paused ? int(singleStep) : 1;
        }
        // После остановки отладчиком или сворачивания окно остаётся отзывчивым.
        m_pending = std::min(m_pending + elapsed, 4 * m_step);
        const int count = int(m_pending / m_step);
        m_pending -= count * m_step;
        return count;
    }
private:
    double m_previous, m_step, m_pending = 0;
};
