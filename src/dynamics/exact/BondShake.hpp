#pragma once
// Подбор сил сочленений, при которых связи выполнены в конце отрезка точно.
//
// Сила связи постоянна на отрезке и направлена как в его начале, а тела за отрезок поворачиваются, и связь,
// выполненная «по касательной», в конце отрезка расходится. Поэтому нарушение C в конце отрезка гасится поправкой
// −2 C / h к конечной скорости вдоль связи (перемещение при постоянной силе — средняя скорость на h). Это схема SHAKE:
// она симметрична во времени и, в отличие от сдвига тел на место без изменения скоростей, не накачивает энергию.
// Ryckaert, Ciccotti, Berendsen, «Numerical integration of the Cartesian equations of motion of a system with
// constraints», J. Comput. Phys. 23, 1977.

#include "Rate.hpp"
#include "joints/JointSet.hpp"
#include "memory/StepMemory.hpp"

#include <limits>
#include <vector>

namespace kp {

class BondShake {
public:
    enum class Verdict {
        Found,   // связи выполнены
        Again,   // решить ещё раз, с новой поправкой bias
        TooLong, // подбор не сходится: отрезок надо укоротить
    };

    // before — тела в начале отрезка, h — его длина, с.
    BondShake(const JointSet& joints, const std::vector<Body>& before, Real h)
        : m_joints(joints), m_before(before), m_h(h) {}

    // Судит силы rates очередного прохода. Первый проход идёт без поправки и служит точкой отсчёта.
    Verdict judge(const StepArray<Rate>& rates);
    // Поправки к скоростям связей в конце отрезка, м/с и рад/с.
    const StepArray<Real>& bias() const { return m_bias; }

private:
    bool hasDiverged(const StepArray<Rate>& rates);
    void measureErrors(const StepArray<Rate>& rates);
    void updateRelaxation();

    const JointSet& m_joints;
    const std::vector<Body>& m_before;
    Real m_h;

    int m_pass = 0;
    StepArray<Real> m_bias, m_errors, m_previousErrors; // по связям
    StepArray<Vector3> m_startSpin; // угловые скорости тел в середине отрезка на первом проходе, рад/с
    Real m_worst = 0, m_previousWorst = std::numeric_limits<Real>::infinity();
    Real m_relaxation = 1;
};

} // namespace kp
