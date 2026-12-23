#pragma once
// Сочленения в шаге M. С запертой точкой — шаровое, шарнир, жёсткое — своим ядром, как у Box3D (PointJoints);
// прочие — строками быстрого шага K (SoftJoint), которые строятся по нынешним позам и заново после каждого сдвига тел.

#include "PointJoints.h"

#include <algorithm>

namespace kp::boxstep {

class JointRows {
public:
    JointRows(const JointSet& joints, const std::vector<Body>& bodies, const StepArray<BodySolverData>& data,
              std::vector<std::vector<Real>>& memory)
        : m_joints(joints), m_memory(memory), m_points(joints, bodies, data, memory, m_rest)
    {
        memory.resize(joints.size());
        if (m_rest.empty()) return;
        m_posed = bodies;
        m_scratch.resize(bodies.size());
        for (const size_t j : m_rest) m_members.push_back(joints[j].a), m_members.push_back(joints[j].b);
        std::sort(m_members.begin(), m_members.end());
        m_members.erase(std::unique(m_members.begin(), m_members.end()), m_members.end());
        for (const int member : m_members) {
            m_scratch[size_t(member)].inverseMass = bodies[size_t(member)].mass.inverseMass;
            m_scratch[size_t(member)].inverseInertia = inverseInertiaInWorld(bodies[size_t(member)]);
        }
        build();
    }

    // Позы сочленённых тел — начало кадра плюс сдвиг решателя (publish), связи — заново по ним.
    void follow(const std::vector<Body>& bodies, const StepArray<BodyState>& states)
    {
        m_points.poseChanged();
        if (m_members.empty()) return;
        for (const int member : m_members) {
            Body& body = m_posed[size_t(member)];
            body = bodies[size_t(member)];
            publish(body, states[size_t(member)]);
            m_scratch[size_t(member)].inverseInertia = inverseInertiaInWorld(body);
        }
        build();
    }

    void apply(StepArray<BodyState>& states, Pass pass, const Step& step)
    {
        if (pass == Pass::warm) m_points.warmStart(states);
        else m_points.solve(states, step, pass == Pass::push);
        if (m_links.empty()) return;
        for (const int member : m_members) m_scratch[size_t(member)].v = real(states[size_t(member)].v), m_scratch[size_t(member)].w = real(states[size_t(member)].w);
        const auto softness = Softness::make(std::min(step.jointHz, 0.25f * step.invH), step.jointDamping, step.h);
        for (SoftJoint& link : m_links) {
            if (pass == Pass::warm) link.warmStart(m_scratch);
            else link.solve(m_scratch, pass == Pass::push, step.h, softness, step.pushSpeed);
        }
        for (const int member : m_members) states[size_t(member)].v = narrow(m_scratch[size_t(member)].v), states[size_t(member)].w = narrow(m_scratch[size_t(member)].w);
    }

    // Импульсы — в память сочленений (тёплый старт следующего кадра), реакции за кадр из n подшагов — в reactions
    // (JointReaction): с запертой точкой — своим ядром, прочие — по связям K.
    void store(const StepArray<BodyState>& states, std::vector<JointReaction>& reactions, int n)
    {
        m_points.store(m_memory);
        reactions.assign(m_memory.size(), {});
        m_points.react(states, reactions, n);
        for (const size_t j : m_rest) {
            m_joints[j].writeBonds(m_posed, m_posed, m_bonds);
            reactions[j] = rowReaction(m_bonds, m_memory[j], n);
        }
    }

private:
    void build()
    {
        m_links.clear();
        for (const size_t j : m_rest) {
            m_joints[j].writeBonds(m_posed, m_posed, m_bonds);
            if (m_memory[j].size() != m_bonds.size()) m_memory[j].assign(m_bonds.size(), 0);
            for (size_t k = 0; k < m_bonds.size(); ++k)
                if (!m_bonds[k].idle) m_links.emplace_back(&m_bonds[k], 1, m_scratch, &m_memory[j][k]);
        }
    }

    const JointSet& m_joints;
    std::vector<std::vector<Real>>& m_memory;
    std::vector<size_t> m_rest;           // сочленения не с запертой точкой — строками K
    PointJoints m_points;
    std::vector<Body> m_posed;            // тела по позам решателя — только сочленённые (m_members) обновляются после сдвига
    std::vector<int> m_members;
    std::vector<Bond> m_bonds;
    StepArray<SoftJoint> m_links;
    StepArray<SolverBody> m_scratch;      // скорости и инерция сочленённых тел в типах K
};

} // namespace kp::boxstep
