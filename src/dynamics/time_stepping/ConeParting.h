#pragma once
// Глубокие точки острова расходятся сдвигом поз после последнего толчка: скоростей тел и импульсов он не меняет.

#include <dynamics/time_stepping/ConeRound.h>
#include <dynamics/time_stepping/ConeSolver.h>

namespace kp {

class ConeParting {
public:
    ConeParting(ConeSystem& system, const ConeSolver::Parting& rule) : m_system(system), m_rule(rule) {}
    // Скорости сдвига — в system.velocity; scale — скорости острова, м/с.
    void solve(ConeRound& round, Real scale, int most);

private:
    ConeSystem& m_system;
    ConeSolver::Parting m_rule;
};

} // namespace kp
