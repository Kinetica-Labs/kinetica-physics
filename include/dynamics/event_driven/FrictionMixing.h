#pragma once
// Чередование «нормали и стоящие пары — трение скользящих пар» в решателе точного шага: ускорение и лучший из кругов.

#include <math/AndersonMixing.h>
#include <dynamics/event_driven/PairFriction.h>

#include <limits>

namespace kp {

// Импульсы трения скользящих пар — неподвижная точка круга чередования. Само чередование у предела трения и в клиньях ходит вокруг неё: у
// раскачанной цепи обрывался 81 % подборов, у холмов — 50 %.
class FrictionMixing {
public:
    FrictionMixing(ContactRows& state, PairFriction& friction, const ContactSystem& system) : m_state(state), m_friction(friction), m_system(system) {}

    // Обход трения начинается: запоминает импульсы, с которых он идёт.
    void start();
    // Обход кончен, worst — наибольшая поправка скорости за круг: заменяет найденные импульсы ускоренными.
    void mix(Real worst);
    // Подбор оборван: возвращает импульсы круга с наименьшей поправкой.
    void restoreBest();

private:
    using Pair = ContactRows::Pair;
    using Slip = ContactRows::Slip;

    void forget(); // прежние круги больше не годятся: сменился набор скользящих пар или подбор ушёл далеко
    StepArray<Real> impulses() const;
    void set(Pair& pair, const Slip& impulse);

    ContactRows& m_state;
    PairFriction& m_friction;
    const ContactSystem& m_system;
    StepArray<size_t> m_sliding; // скользящие пары: их импульсы и смешиваются
    AndersonMixing m_mixing{StepArray<Real>{}};
    StepArray<Real> m_before;
    StepArray<Slip> m_best; // по парам задачи
    Real m_least = std::numeric_limits<Real>::infinity();
};

} // namespace kp
