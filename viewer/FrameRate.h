#pragma once

// Текущая частота кадров окна, как в игре: сколько кадров нарисовано за последние полсекунды, в пересчёте на секунду.
// Обновляется дважды в секунду: число, которое меняется с каждым кадром, не прочесть.
class FrameRate {
public:
    // Вызывается раз в кадр; now — часы окна, с. Возвращает кадров в секунду.
    double add(double now) {
        ++m_frames;
        if (now - m_since >= 0.5) m_value = m_frames / (now - m_since), m_frames = 0, m_since = now;
        return m_value;
    }
private:
    double m_since = 0, m_value = 0;
    int m_frames = 0;
};
