#pragma once
// Один круг проксимального метода на острове: опора и трение решаются одной выпуклой задачей в скоростях тел
//
//   v = argmin ½ |v − v₀|²_M + Σ |P_K(λ₀ − ρ (J v + b))|² / 2ρ
//
// Здесь λ₀ и b — startImpulse и bias точек, ρ — их жёсткость в круге. Круги идут один за другим, пока ответ
// не станет законом Кулона (ConeSolver). Сначала круг решает прямо-двойственный метод Ньютона (Alart, Curnier
// 1991): импульсы точек — свои неизвестные, и точки меняют своё дело все разом. Сходимость его не обещана.
// Если он не сошёлся, идёт метод Ньютона с точным поиском вдоль шага (Castro и др. 2022, arXiv:2110.10107):
// цель выпукла, и она убывает с каждым шагом.

#include "ConeSystem.hpp"

namespace kp {

class ProximalRound {
public:
    using Twist = ConeSystem::Twist;
    explicit ProximalRound(ConeSystem& system) : m_system(system) {}

    // violation — нарушение закона, с которого круг начинается, м/с; speedScale — скорость острова, м/с:
    // точнее её доли круг не решается. isQuiet — покой: решать грубее, но сделать хотя бы один шаг.
    void setTolerance(Real violation, Real speedScale, bool isQuiet);
    Real tolerance() const { return m_tolerance; } // м/с
    Real residual() const { return m_residual; }   // остаток решённого круга, м/с

    // v₀ — скорости острова. К этому времени скорости точек уже посчитаны, а закон проверен при λ₀.
    void saveStartVelocities() { m_startVelocity = m_system.velocity; }
    void restart(); // от v₀ заново: скорости точек и первая проверка закона

    // Готовый ответ ConeSolver::hold нарушает закон меньше чем на violation, м/с.
    bool holdingAnswerIsCloser(Real violation) const;

    // От готового ответа hold, если startsFromHolding, иначе от λ₀ и v₀. false — не сошёлся за maxSteps
    // шагов.
    bool solvePrimalDual(int maxSteps, bool startsFromHolding);
    void solveByLineSearch(int maxSteps);

    // Импульсы — точкам, скорости — точно по ним, и что каждая точка делает. Ответ: ни одна не скользит.
    // share — доля подшага у толчка.
    bool commitSolution(Real share);

    int newtonSteps = 0; // шагов Ньютона; обнуляет вызывающий

private:
    // Прямо-двойственные прыжки.
    Real startFromHolding();
    Real updatePoints(bool shared);
    void newtonStep();

    // Шаг Ньютона с поиском вдоль направления.
    void updateImpulses();
    Real measureResidual();
    void lineSearchStep();
    Real solveDirection();
    void moveAlong(Real fraction);
    Real slopeAt(Real fraction);
    Real findFraction(Real slopeAtStart, Real slopeAtEnd);

    // Доля найденного изменения импульсов, которую берёт оборванный круг.
    Real safeFraction() const;

    ConeSystem& m_system;
    StepArray<Twist> m_startVelocity; // v₀
    StepArray<Twist> m_impulseChange; // Jᵀ (λ − λ₀)
    StepArray<Twist> m_antigradient;  // антиградиент цели: Jᵀ (λ − λ₀) − M (v − v₀)
    Real m_startViolation = 0;        // м/с, нарушение, с которого круг начался
    Real m_residual = 0;              // м/с, остаток круга
    Real m_tolerance = 0;             // м/с, остаток, с которым круг считается решённым
    // Производная ½ |v − v₀|²_M вдоль шага в его доле t: m_kineticSlope + t · m_kineticCurvature.
    Real m_kineticSlope = 0, m_kineticCurvature = 0;
    bool m_needsStep = false;   // круг покоя обязан сделать хотя бы один шаг
    bool m_hasDiverged = false; // прыжки разошлись дальше начала
};

} // namespace kp
