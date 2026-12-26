#pragma once
// Предсказывает до решения, какие касания за этот толчок сойдутся и будут держать (ConeSolver::hold).
//
// Проход идёт от опоры вверх, как shock propagation (Guendelman и др. 2003): опора считается бесконечно
// тяжёлой, у тела, которое догнало уже остановленное, гасится скорость сближения с ним, и уже о это тело
// останавливаются следующие. Скорости такой проход не исправляет: он не передаёт моментов, и стопки от него
// падают. Он только отмечает точки, которые будут держать; скорости и импульсы найдёт решение. Без
// предсказания каждый куб падающего столбика стоил бы отдельного шага метода Ньютона.

#include "ConeSystem.hpp"

namespace kp {

class LandingPrediction {
public:
    explicit LandingPrediction(ConeSystem& system) : m_system(system) {}
    // Толчок в долю подшага share; forceSpeed — скорость, которую дают телу за подшаг внешние силы, м/с.
    void predictHolding(Real share, Real forceSpeed);

private:
    using Twist = ConeSystem::Twist;

    void start(Real share);
    bool willTouch(Real speed) const;
    bool propagate(size_t patchIndex, const Lanes& touchSpeed);
    void stopBody(size_t patchIndex, bool isReachedA, const Lanes& now);
    Lanes closingSpeed(size_t patchIndex, const StepArray<Twist>& velocitiesA,
                       const StepArray<Twist>& velocitiesB) const;

    ConeSystem& m_system;
    StepArray<Twist> m_velocityBefore, m_velocityAfter; // по телам: скорости до остановки и после неё
    StepArray<char> m_isReached;                        // по телам: проход до него дошёл
};

} // namespace kp
