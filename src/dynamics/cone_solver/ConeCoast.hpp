#pragma once
// Накат: толчки, в которых ни одна точка не меняет состояния, и касания решать не нужно. Поэтому остров в
// покое дёшев.
//
// Подстановка (ConeSolver::hold) оставляет запас: на столько точкам можно пройти, пока одна из них не дойдёт
// до края конуса или не коснётся. Пока запаса хватает, толчок — линейная задача про одни тела на готовом
// разложении,
//
//   (M + Jᵀ ρ J) v = M v₀,
//
// а если v₀ равна нулю с точностью kBalancedShare, силы уже уравновешены, и подстановки нет вовсе. Накат не
// трогает импульсы и зазоры точек: он копит скорости тел и отдаёт их точкам разом, когда накат кончился.

#include "ConeKick.hpp"

namespace kp {

class ConeCoast {
public:
    using Twist = ConeKick::Twist;
    ConeCoast(ConeSystem& system, ConeKick& kick) : m_system(system), m_kick(kick) {}

    // Новый остров: накопленное накатом пропадает, не дойдя до точек.
    void clear() { m_isCoasting = false; }
    // Толчки накатом с номера first до last включительно, где last — последний толчок кадра; ответ — сколько
    // их прошло. Импульсы и зазоры точек к концу вызова уже обновлены.
    int run(int first, int last);
    // Один толчок в долю подшага share. false — запаса не хватило, толчок надо решать.
    bool runOnce(Real share, bool bodiesMove);
    // Отдаёт точкам накопленное накатом: импульсы и зазоры. Нужно после runOnce, прежде чем смотреть на точки.
    void applyToPatches();

private:
    void startStep(Real share);
    Real solveBodies();
    void beginCoasting();
    void addStep(Real share, bool isSolved, bool bodiesMove);

    ConeSystem& m_system;
    ConeKick& m_kick;
    StepArray<Twist> m_pressedSum; // по телам: сумма скоростей накатов, у которых менялись импульсы, делённых на долю
    bool m_isCoasting = false;     // толчки накатом импульсам точек ещё не прибавлены
};

} // namespace kp
