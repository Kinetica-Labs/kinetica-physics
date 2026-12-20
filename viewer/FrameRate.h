#pragma once

#include <cstdio>
#include <string>

// Текущая частота кадров окна, как в игре: сколько кадров нарисовано за последние полсекунды, в пересчёте на секунду, и
// средние за те же полсекунды мс физики и рисования на кадр. Обновляется дважды в секунду: число, которое меняется с каждым
// кадром, не прочесть.
class FrameRate {
public:
    struct Frame {
        double rate = 0, physics = 0, draw = 0; // кадров в секунду; мс на кадр
    };
    // Вызывается раз в кадр; now — часы окна, с; physics и draw — мс этого кадра.
    const Frame& add(double now, double physics, double draw) {
        ++m_frames, m_sum.physics += physics, m_sum.draw += draw;
        if (now - m_since >= 0.5) m_value = {m_frames / (now - m_since), m_sum.physics / m_frames, m_sum.draw / m_frames}, m_frames = 0, m_sum = {}, m_since = now;
        return m_value;
    }

private:
    double m_since = 0;
    Frame m_value, m_sum;
    int m_frames = 0;
};

// Что задаёт темп окна: кадр (физика и рисование, мс) против срока экрана 1000 / hertz. Окно не рисует чаще экрана
// (presentFrame), поэтому при коротком кадре предел — экран, и рядом — сколько кадров дал бы кадр без ожидания.
inline std::string paceOf(double physics, double draw, int hertz) {
    char text[96];
    if (physics + draw < 0.9 * 1000.0 / hertz)
        std::snprintf(text, sizeof text, "предел — экран %d Гц (без него — до %.0f)", hertz, 1000.0 / (physics + draw > 0.01 ? physics + draw : 0.01));
    else std::snprintf(text, sizeof text, "предел — %s", physics >= draw ? "физика" : "рисование");
    return text;
}
