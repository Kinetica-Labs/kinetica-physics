#pragma once

#include <algorithm>
#include <cstdio>
#include <string>

// Текущая частота кадров окна, как в игре: сколько кадров нарисовано за последние полсекунды, в пересчёте на секунду, и за те
// же полсекунды: средние мс физики и рисования на кадр, сколько шагов мира сделано на деле, мс одного шага — средние и
// наибольшие. Обновляется дважды в секунду: число, которое меняется с каждым кадром, не прочесть.
class FrameRate {
public:
    struct Frame {
        double rate = 0, physics = 0, draw = 0; // кадров в секунду; мс на кадр
        double steps = 0;                       // шагов мира в секунду на деле; на паузе — ноль
        double step = 0, longest = 0;           // мс на шаг мира, средние и наибольшие; пока мир стоит — прежние
    };
    // Вызывается раз в кадр; now — часы окна, с; physics и draw — мс этого кадра, steps — шагов мира в нём.
    const Frame& add(double now, double physics, double draw, int steps) {
        ++m_frames, m_steps += steps, m_sum.physics += physics, m_sum.draw += draw;
        if (steps > 0) m_sum.longest = std::max(m_sum.longest, physics / steps);
        if (const double passed = now - m_since; passed >= 0.5) {
            const bool isMoving = m_steps > 0;
            m_value = {m_frames / passed, m_sum.physics / m_frames, m_sum.draw / m_frames, m_steps / passed,
                       isMoving ? m_sum.physics / m_steps : m_value.step, isMoving ? m_sum.longest : m_value.longest};
            m_frames = m_steps = 0;
            m_sum = {};
            m_since = now;
        }
        return m_value;
    }

private:
    double m_since = 0;
    Frame m_value, m_sum;
    int m_frames = 0, m_steps = 0;
};

// Что задаёт темп окна: кадр (физика и рисование, мс) против срока экрана 1000 / hertz. Окно не рисует чаще экрана
// (presentFrame), поэтому при коротком кадре предел — экран, и рядом — сколько кадров дал бы кадр без ожидания. Кадр
// короткий, а кадров меньше экрана — время ушло на ожидание вне физики и рисования (rate — кадров в секунду): так окно на
// карте ждало, пока карту занимал gpu-show (46 кадров/с при кадре 9,4 мс).
inline std::string paceOf(double rate, double physics, double draw, int hertz) {
    char text[256];
    const double frame = physics + draw;
    if (rate <= 0) return "";
    if (frame >= 0.9 * 1000.0 / hertz) std::snprintf(text, sizeof text, "предел — %s", physics >= draw ? "физика" : "рисование");
    else if (rate < 0.9 * hertz)
        std::snprintf(text, sizeof text, "предел — ожидание вне физики и рисования, %.1f мс на кадр (карту или процессор занимают другие программы)", 1000.0 / rate - frame);
    else std::snprintf(text, sizeof text, "предел — экран %d Гц (без него — до %.0f)", hertz, 1000.0 / (frame > 0.01 ? frame : 0.01));
    return text;
}
