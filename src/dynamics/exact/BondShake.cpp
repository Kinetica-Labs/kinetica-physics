#include "BondShake.hpp"

#include <algorithm>

namespace kp {
namespace {

constexpr Real kBondResolved = Real(1e-11); // м и рад: при меньшем нарушении связь выполнена
constexpr int kMaxBondPasses = 12;

} // namespace

BondShake::Verdict BondShake::judge(const StepArray<Rate>& rates) {
    if (hasDiverged(rates)) return Verdict::TooLong;
    measureErrors(rates);
    updateRelaxation();

    const bool isFound = m_worst <= kBondResolved;
    const bool isStuck = m_pass >= 3 && m_worst > m_previousWorst / 2;
    if (!isFound && (isStuck || m_pass == kMaxBondPasses)) return Verdict::TooLong;

    for (size_t k = 0; k < m_errors.size(); ++k) m_bias[k] -= m_relaxation * 2 * m_errors[k] / m_h;
    m_previousWorst = m_worst;
    m_previousErrors = m_errors;
    ++m_pass;
    return isFound ? Verdict::Found : Verdict::Again;
}

// Поправка связей — малая добавка к движению без неё: нарушение C в конце отрезка второго порядка по повороту тел.
// Если она меняет поворот тела за отрезок больше чем на kMaxTurn, подбор разошёлся (тяжёлый груз на лёгкой цепи):
// касательная поправка «−2 C / h» отклик уже не описывает, а честно интегрировать такое пробное состояние — миллионы
// частей поворота (integratePosition).
bool BondShake::hasDiverged(const StepArray<Rate>& rates) {
    const std::vector<Body> middle = middleOf(m_before, rates, m_h);
    if (m_pass == 0) {
        for (const Body& body : middle) m_startSpin.push_back(body.angularVelocity());
        return false;
    }
    for (size_t i = 0; i < middle.size(); ++i)
        if ((middle[i].angularVelocity() - m_startSpin[i]).length() * m_h > kMaxTurn) return true;
    return false;
}

void BondShake::measureErrors(const StepArray<Rate>& rates) {
    const std::vector<Body> end = endOf(m_before, rates, m_h);
    m_errors.clear();
    m_worst = 0;
    for (const Joint& joint : m_joints) {
        for (const Bond& bond : joint.bonds(end, end)) {
            m_errors.push_back(bond.error);
            m_worst = std::max(m_worst, abs(bond.error));
        }
    }
    m_bias.resize(m_errors.size(), 0);
}

// Поправка «−2 C / h» верна по касательной; тело поворачивается, и настоящий отклик отличается от касательного в одно
// и то же число раз. Это число видно по тому, какая доля прошлого нарушения осталась, и поправка делится на него
// (ускорение Эйткена). Сравнивать нарушения можно с третьего прохода: тогда оба получены при одних и тех же уточнённых
// ускорениях.
void BondShake::updateRelaxation() {
    if (m_pass < 2) return;
    Real along = 0;
    Real squared = 0;
    for (size_t k = 0; k < std::min(m_errors.size(), m_previousErrors.size()); ++k) {
        along += m_errors[k] * m_previousErrors[k];
        squared += m_previousErrors[k] * m_previousErrors[k];
    }
    if (squared > 0)
        m_relaxation = std::min(Real(1.5), std::max(Real(0.25), m_relaxation / (1 - along / squared)));
}

} // namespace kp
