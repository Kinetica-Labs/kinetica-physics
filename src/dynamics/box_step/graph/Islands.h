#pragma once
// Острова кадра: тела с массой, связанные касаниями и сочленениями, — объединением множеств (Tarjan 1975). Тело без массы островов не связывает.

#include <dynamics/box_step/ContactGraph.h>
#include <joints/JointSet.h>
#include <math/StepMemory.h>

namespace kp::boxstep {

class Islands {
public:
    Islands(const std::vector<Body>& bodies, const EdgeArray& edges, const JointSet& joints);
    int of(int body) const { return m_root[size_t(body)]; } // меньшее тело острова
    int of(const ContactEdge& edge) const { return of(edge.dynamicA ? edge.a : edge.b); }
    bool touched(int body) const { return m_touched[size_t(body)] != 0; } // у тела есть касания

private:
    StepArray<int> m_root;
    StepArray<char> m_touched;
};

} // namespace kp::boxstep
