#pragma once
#include <algorithm>
#include <cmath>

// Сколько шагов мира сделать за кадр окна. Шаг мира фиксирован, и мир идёт по часам, пока физика и рисование за ними
// успевают.
class PlaybackClock {
public:
    PlaybackClock(double now, double step, double refresh) : m_previous(now), m_step(step), m_refresh(refresh) {}

    // physics и draw — сколько, с, заняли прошлый шаг мира и прошлое рисование.
    int steps(double now, bool paused, bool singleStep, bool recording, double physics, double draw) {
        const double elapsed = now - m_previous;
        m_previous = now;
        if (paused || recording) {
            m_pending = 0;
            return paused ? int(singleStep) : 1;
        }
        // После остановки отладчиком или сворачивания окно остаётся отзывчивым.
        // Запас в шаг: иначе дрожание часов отнимает его у kMost.
        m_pending = std::min(m_pending + elapsed, (kMost + 1) * m_step);
        const int count = std::min(int(m_pending / m_step), needed(physics, draw));
        m_pending -= count * m_step;
        return count;
    }
private:
    // Наименьшее число шагов за кадр, с которым окно идёт в ногу с часами: кадр — шаги и рисование — ждёт срока экрана.
    // Догонять сразу всё нельзя: после одной заминки кадр из двух шагов опаздывает сам, и окно застревает на половине
    // частоты, хотя один шаг в срок укладывается. Физика медленнее часов — по шагу за кадр: картина замедляется, но
    // окно отзывчиво.
    int needed(double physics, double draw) const {
        for (int n = 1; n <= kMost; ++n) { // 5 % — экран на 59 Гц
            const double shown = std::max(1.0, std::ceil((n * physics + draw) / m_refresh)) * m_refresh;
            if (shown < 1.05 * n * m_step) return n;
        }
        return 1;
    }

    static constexpr int kMost = 4; // шагов мира за кадр
    double m_previous, m_step, m_refresh, m_pending = 0;
};
