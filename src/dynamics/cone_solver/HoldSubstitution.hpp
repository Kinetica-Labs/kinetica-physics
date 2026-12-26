#pragma once
// Подстановка: точки остаются в том же состоянии, что в прошлый толчок, поэтому задача линейна и решается готовым
// разложением матрицы.

#include "ConeKick.hpp"

namespace kp {

class HoldSubstitution {
public:
    HoldSubstitution(ConeSystem& system, ConeKick& kick) : m_system(system), m_kick(kick) {}

    void startFrame() { m_hasMovingSupport = false; }
    // Ответ — подчинились ли точки. Если нет, скорости и импульсы лежат в system как начало кругов.
    bool hold();
    Real deepest() const { return m_deepest; } // м: наименьший зазор после подставленного толчка

private:
    void acceptHolding();
    void commitHolding();
    Real substitute();
    void solveHoldingSystem();
    Real answerPoints();
    bool isAnswerObeyed();

    ConeSystem& m_system;
    ConeKick& m_kick;
    Real m_deepest = 0;
    bool m_hasMovingSupport = false; // опора без массы движется
};

} // namespace kp
