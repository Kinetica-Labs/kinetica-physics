#include "JointSolver.hpp"

#include <algorithm>

namespace kp {

JointSolver::JointSolver(const JointSet& joints, const std::vector<Body>& bodies, StepArray<BodySolverData>& data,
                         std::vector<std::vector<Real>>& memory, float h)
    : m_joints(joints), m_memory(memory), m_points(joints, bodies, data, memory, m_otherJoints, h) {
    memory.resize(joints.size());
    // Предел скорости вращения держал бы колёса зацепления и отнимал у них энергию.
    for (const size_t j : m_otherJoints) data[joints[j].a].fastRotation = data[joints[j].b].fastRotation = true;
}

void JointSolver::acceptPlan(const std::vector<Body>& bodies) {
    m_points.settleLines(m_otherJoints);
    if (m_otherJoints.empty()) return;

    m_posedBodies = bodies;
    m_solverBodies.resize(bodies.size());
    collectJointBodies();
    for (const int member : m_jointBodies) {
        m_solverBodies[member].inverseMass = bodies[member].mass.inverseMass;
        m_solverBodies[member].inverseInertia = inverseInertiaInWorld(bodies[member]);
    }
    build();
}

void JointSolver::refreshPoses(const std::vector<Body>& bodies, const StepArray<BodyState>& states) {
    m_points.invalidatePose();
    if (m_jointBodies.empty()) return;

    for (const int member : m_jointBodies) {
        Body& body = m_posedBodies[member];
        body = bodies[member];
        writeToBody(body, states[member]);
        m_solverBodies[member].inverseInertia = inverseInertiaInWorld(body);
    }
    build();
}

void JointSolver::solve(StepArray<BodyState>& states, SolverPass pass, const SubstepSettings& step) {
    if (pass == SolverPass::WarmStart)
        m_points.warmStart(states);
    else
        m_points.solve(states, step, pass == SolverPass::PushOut);
    if (!m_softJoints.empty()) solveRows(states, pass, step);
}

void JointSolver::finishFrame(const StepArray<BodyState>& states, std::vector<JointReaction>& reactions, int substeps) {
    m_points.store(m_memory);
    reactions.assign(m_memory.size(), {});
    m_points.writeReactions(states, reactions, substeps);
    for (const size_t j : m_otherJoints) {
        m_joints[j].writeBonds(m_posedBodies, m_posedBodies, m_bonds);
        reactions[j] = rowReaction(m_bonds, m_memory[j], substeps);
    }
}

// Тела сочленений из m_otherJoints, каждое один раз, по возрастанию номеров.
void JointSolver::collectJointBodies() {
    for (const size_t j : m_otherJoints) {
        m_jointBodies.push_back(m_joints[j].a);
        m_jointBodies.push_back(m_joints[j].b);
    }
    std::sort(m_jointBodies.begin(), m_jointBodies.end());
    m_jointBodies.erase(std::unique(m_jointBodies.begin(), m_jointBodies.end()), m_jointBodies.end());
}

// Строки решателя — по связям каждого сочленения при нынешних позах. Строка копирует свою связь, поэтому m_bonds
// переписывается следующим сочленением.
void JointSolver::build() {
    m_softJoints.clear();
    for (const size_t j : m_otherJoints) {
        m_joints[j].writeBonds(m_posedBodies, m_posedBodies, m_bonds);
        if (m_memory[j].size() != m_bonds.size()) m_memory[j].assign(m_bonds.size(), 0);
        for (size_t k = 0; k < m_bonds.size(); ++k)
            if (!m_bonds[k].idle) m_softJoints.emplace_back(m_bonds[k], m_solverBodies, m_memory[j][k]);
    }
}

void JointSolver::solveRows(StepArray<BodyState>& states, SolverPass pass, const SubstepSettings& step) {
    for (const int member : m_jointBodies) {
        m_solverBodies[member].v = toReal(states[member].linearVelocity);
        m_solverBodies[member].w = toReal(states[member].angularVelocity);
    }

    const Softness softness = jointSoftness(step);
    for (SoftJoint& row : m_softJoints) {
        if (pass == SolverPass::WarmStart)
            row.warmStart(m_solverBodies);
        else
            row.solve(m_solverBodies, pass == SolverPass::PushOut, step.h, softness, step.pushSpeed);
    }

    for (const int member : m_jointBodies) {
        states[member].linearVelocity = toFloat(m_solverBodies[member].v);
        states[member].angularVelocity = toFloat(m_solverBodies[member].w);
    }
}

} // namespace kp
