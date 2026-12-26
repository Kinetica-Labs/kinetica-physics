#pragma once
// Учёт энергии цепочки (Linkage). Сочленения работы не совершают, поэтому энергия после подшага обязана равняться
// энергии перед ним: кинетическая — той, что была перед толчком, с поправкой на работу сил. Схема колеблется около неё,
// но у цепи, натянувшейся рывком, лёгкие звенья проходят за подшаг слишком большой угол, и отклонения копятся в одну
// сторону. Их сумма ведётся от кадра к кадру — и прибыль, и потери; прибыль сверх предела снимается со скоростей.

#include "LinkedBody.hpp"
#include "PointLockRow.hpp"

namespace kp {

constexpr Real kMostGainedEnergy = Real(0.01); // доля энергии цепочки: большая прибыль снимается

class LinkageEnergy {
public:
    // members — номера сочленений цепочки в rows; h — подшаг, с.
    LinkageEnergy(const StepArray<int>& members, const StepArray<PointLockRow>& rows,
                  const StepArray<LinkedBody>& linked, const std::vector<Body>& bodies, float h);

    void beforePush(const StepArray<LinkedBody>& linked, const StepArray<BodyState>& states);
    void afterPush(const StepArray<LinkedBody>& linked, const StepArray<BodyState>& states);
    // Подшаг закончен, скорости расхождения погашены: снимает лишнее и возвращает потерянное (returnLoss) общим
    // множителем — сочленений он не нарушает.
    // Толчок решён с плечами середины подшага (MidpointPush): потерю этого подшага вернёт removeGain.
    void returnLoss() { m_returnsLoss = true; }
    void removeGain(const StepArray<LinkedBody>& linked, StepArray<BodyState>& states);
    // Прибыль, накопленная к концу кадра, — поровну в сочленения: с ними она переживёт кадр.
    void store(const StepArray<int>& members, StepArray<PointLockRow>& rows) const;

private:
    void changeEnergy(const StepArray<LinkedBody>& linked, StepArray<BodyState>& states, Real energy,
                      Real change) const;

    bool m_isAnchored{}; // держится за неподвижное тело
    bool m_isDriven{};   // держится за тело, движимое извне: оно совершает работу, и учёт не ведётся
    Real m_scale{};      // Дж: силы кадра на длине цепочки — масштаб её энергии, когда скорости малы
    Real m_start{};      // Дж: кинетическая энергия перед толчком
    Real m_startGain{};  // Дж: прибыль, накопленная до этого подшага, и работа сил в нём
    Real m_gain{};       // Дж: прибыль, накопленная вместе с ним
    bool m_returnsLoss = false;
};

} // namespace kp
