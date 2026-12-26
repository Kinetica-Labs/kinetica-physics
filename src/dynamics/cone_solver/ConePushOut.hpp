#pragma once
// Выталкивание: после последнего толчка кадра тела, вошедшие друг в друга глубже допустимого, расходятся
// сдвигом поз. Скоростей тел и импульсов касаний он не меняет, но обнуляет трение площадок: после него
// остров не решается.

#include "ProximalRound.hpp"

namespace kp {

class ConePushOut {
public:
    // Точки глубже depth идут к поверхности, но не дальше maxShift, м.
    ConePushOut(ConeSystem& system, Real depth, Real maxShift)
        : m_system(system), m_depth(depth), m_maxShift(maxShift) {}
    // Ответ — скорости сдвига тел в system.velocity. speedScale — характерная скорость острова, м/с: от неё
    // зависит точность решения.
    void solve(ProximalRound& round, Real speedScale, int maxSteps);

private:
    ConeSystem& m_system;
    Real m_depth, m_maxShift;
};

} // namespace kp
