#include "ConeCoast.hpp"
#include "ConeMath.hpp"

namespace kp {

// Идёт по толчкам, пока хватает запаса. Первый и последний толчок кадра — половинные, а последний тел не
// двигает.
int ConeCoast::run(int first, int last) {
    const Real slackBefore = m_kick.slack;
    Real slackLeft = slackBefore;
    int next = first;
    while (next <= last && runOnce((next == 0 || next == last) ? Real(0.5) : Real(1), next < last)) {
        ++next;
        slackLeft = m_kick.slack;
    }
    if (next > first) {
        m_kick.maxPointTravel = m_system.substep * (slackBefore - slackLeft);
        applyToPatches();
    }
    return next - first;
}

// Один толчок накатом: скорости тел находятся без точек, а на путь точек тратится запас. Сравнения записаны
// отрицанием, чтобы с нечислом накат отказывал.
bool ConeCoast::runOnce(Real share, bool bodiesMove) {
    if (!(m_kick.slack > 0) || !m_system.isFactorForHolding || !m_kick.isWarm) return false;

    startStep(share);
    Real pointSpeed = m_system.pointSpeedBound(m_system.solveVector);
    const bool isSolved = pointSpeed > kBalancedShare * m_kick.contactSpeed;
    if (isSolved) pointSpeed = solveBodies();
    pointSpeed /= share; // запас — в скоростях целого подшага: у половинного толчка импульсы вдвое меньше
    if (!(pointSpeed <= m_kick.slack)) {
        m_kick.slack = 0;
        return false;
    }

    m_kick.slack -= pointSpeed;
    beginCoasting();
    addStep(share, isSolved, bodiesMove);
    m_kick.maxPointTravel = m_system.substep * pointSpeed;
    return true;
}

// Скорости после свободного полёта и прибавки от импульсов: и ответ, если решать не нужно, и правая часть,
// если нужно.
void ConeCoast::startStep(Real share) {
    for (size_t b = 0; b < m_system.bodies.size(); ++b) {
        m_system.velocity[b] = freeFlightVelocity(m_system.bodies[b], share) + all(share) * m_kick.contactGain[b];
        m_system.solveVector[b] = m_system.velocity[b];
    }
}

// Ответ — наибольшая скорость точек после подстановки, м/с.
Real ConeCoast::solveBodies() {
    StepArray<Twist>& step = m_system.solveVector;
    for (size_t b = 0; b < m_system.bodies.size(); ++b) step[b] = momentum(m_system.bodies[b], step[b]);
    m_system.solve();
    return m_system.pointSpeedBound(step);
}

void ConeCoast::beginCoasting() {
    if (m_isCoasting) return;
    m_isCoasting = true;
    m_pressedSum.assign(m_system.velocity.size(), Twist{});
    std::fill(m_kick.summedVelocity.begin(), m_kick.summedVelocity.end(), Twist{});
}

// Скорости тел этого толчка ложатся в сумму накатов. Если толчок решался, импульсы точек изменились: прибавка
// скорости от них идёт в contactGain, а скорость, делённая на долю толчка, — в m_pressedSum.
void ConeCoast::addStep(Real share, bool isSolved, bool bodiesMove) {
    const StepArray<Twist>& step = m_system.solveVector;
    for (size_t b = 0; b < m_system.bodies.size(); ++b) {
        if (isSolved) {
            m_kick.contactGain[b] = m_kick.contactGain[b] + all(1 / share) * (step[b] - m_system.velocity[b]);
            m_pressedSum[b] = m_pressedSum[b] + all(1 / share) * step[b];
        }
        if (bodiesMove) m_kick.summedVelocity[b] = m_kick.summedVelocity[b] + step[b];
        m_system.bodies[b].velocity = step[b];
    }
}

// Накат кончился, и точки получают накопленное. Импульс держащей точки меняется на −ρ J Σv, где Σv — это
// m_pressedSum: накопленный ход растянул её пружину. Зазор меняется на h J Σv, путь точки за накат, где Σv —
// ConeKick::summedVelocity.
void ConeCoast::applyToPatches() {
    if (!m_isCoasting) return;
    m_isCoasting = false;
    for (size_t i = 0; i < m_system.patches.size(); ++i) {
        ConePatch& patch = m_system.patches[i];
        const ConePoints& points = m_system.points[i];
        patch.impulse = patch.impulse -
                        points.holding * points.stiffness * relativePointVelocity(patch, m_pressedSum.data());
        patch.separation += points.live * m_system.substep *
                            relativePointVelocity(patch, m_kick.summedVelocity.data()).x;
    }
}

} // namespace kp
