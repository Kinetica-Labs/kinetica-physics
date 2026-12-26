#pragma once
// Какие острова решаются точно (ConeIslands), а какие — проходами.

#include "dynamics/sequential_impulse/ContactList.hpp"
#include "dynamics/linkage/PointLockRow.hpp"
#include "joints/JointSet.hpp"

namespace kp {

class Islands;

// Для каждого касания — ключ его острова в точном решателе (подвижное тело острова с наименьшим номером) или −1,
// если касание решают проходы. Ползуны и приводы точных островов узнают ключ здесь же (PointLockRow::coneIsland): у их
// острова касаний может и не быть. Пусто — точных островов нет. Острова, где точек больше maxPoints, он не берёт.
StepArray<int> planConeIslands(const ContactList& list, const StepArray<BodyState>& states, const JointSet& joints,
                               StepArray<PointLockRow>& jointRows, const Islands& islands, std::size_t maxPoints);

} // namespace kp
