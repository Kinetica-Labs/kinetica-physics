#pragma once
// Острова кадра: группы тел, связанных касаниями и сочленениями. Решатель считает каждый остров отдельно, а
// покой и сон (RestingIslands) обходят остров целиком. Острова собираются объединением множеств (Tarjan
// 1975): касание связывает тела, которые оба принимают импульсы, а сочленение, пока оно держит, — два тела с
// массой. Тело без массы островов не связывает: стена и тело, движимое извне, остаются в стороне.

#include "collision/ContactGraph.hpp"
#include "joints/JointSet.hpp"
#include "memory/StepMemory.hpp"

namespace kp {

class Islands {
public:
    Islands(const std::vector<Body>& bodies, const EdgeArray& edges, const JointSet& joints);

    // Номер острова — номер его меньшего тела.
    int of(int body) const { return m_root[size_t(body)]; }
    // Остров касания — остров той его стороны, которая принимает импульсы.
    int of(const ContactEdge& edge) const { return of(edge.isActiveA ? edge.a : edge.b); }
    // У тела есть касания, пусть и с теми, кто островов не связывает.
    bool hasContacts(int body) const { return m_hasContacts[size_t(body)] != 0; }

private:
    StepArray<int> m_root;
    StepArray<char> m_hasContacts;
};

} // namespace kp
