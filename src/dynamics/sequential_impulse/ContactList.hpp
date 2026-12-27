#pragma once
// Касания кадра так, как их видят решатели: сами касания, их рёбра в графе, свойства тел, площадки поштучного
// решателя и план — кто какое касание решает. Читают его проходы по касаниям (sequential_impulse/), точный
// решатель островов (cone_solver/) и столбики; каждое касание решает ровно один из них.

#include "ContactConstraint.hpp"
#include "collision/ContactGraph.hpp"
#include "memory/StepMemory.hpp"

namespace kp {

class FrameScheduler;
struct PartPlacement;

struct ContactList {
    ContactArray& contacts;                    // по номеру касания
    EdgeArray& edges;                          // рёбра с теми же номерами; решаются те, у которых isActive()
    const StepArray<BodySolverData>& bodyData; // свойства тел на весь кадр
    const PartPlacement* placement = nullptr;  // формы частей и их места в начале кадра
    FrameScheduler* scheduler = nullptr;       // потоки кадра; без них всё считается в одном потоке
    StepArray<ScalarContactConstraint> scalarConstraints = {}; // площадки, решаемые поштучно
    bool hasRestitution = false;                               // среди касаний есть упругие
    bool sameTopology = true;                                  // касания те же, что в прошлом кадре, и на тех же местах
};

// Доля скольжения пары, которую берёт на себя плечо тела B (остальное — плечо тела A). Круглое тело, по
// которому точка катится, держит её под своим центром, и всё скольжение идёт по другому. Если точка
// закреплена на обоих телах или ни на одном, доля B равна inverseMassA / (inverseMassA + inverseMassB).
inline Real slideShareOnB(const ContactList& list, const Contact& contact) {
    if (contact.pinnedA != contact.pinnedB) return contact.pinnedA ? Real(0) : Real(1);
    const Real inverseMassA = list.bodyData[contact.a()].inverseMass;
    const Real inverseMassB = list.bodyData[contact.b()].inverseMass;
    return inverseMassA / (inverseMassA + inverseMassB);
}

// Кто решает какое касание. Массивы идут по касаниям; пустой массив значит, что таких касаний нет.
struct ContactPlan {
    StepArray<int> coneIsland; // остров точного решателя — его меньшее тело — или −1 (ConePlan.cpp)
    StepArray<int> pillar;     // столбик среди проходов — его нижнее тело — или −1 (PillarPlan.cpp)

    // Касание решают проходы по касаниям.
    bool isSolvedByPasses(size_t contact) const {
        return (coneIsland.empty() || coneIsland[contact] < 0) && (pillar.empty() || pillar[contact] < 0);
    }
};

} // namespace kp
