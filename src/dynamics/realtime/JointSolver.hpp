#pragma once
// Как основной шаг решает все сочленения кадра. Что такое сочленение (шарнир, ползун, трос и прочие) — открытые
// классы движка в joints/; здесь только их решение. Сочленения с запертой точкой — шаровое, шарнир, жёсткое —
// решает PointLockSolver своим ядром, как Box3D. Остальные — строками по одной (SoftJoint): их связи
// строятся по нынешним позам тел и заново после каждого сдвига.
//
// В подшаге FrameSolver зовёт решатель тремя проходами: тёплый старт, поправка ошибки и — после сдвига поз —
// расслабление.

#include "PointLockSolver.hpp"
#include "SoftJoint.hpp"

namespace kp {

class JointSolver {
public:
    // memory — накопленные импульсы по номерам сочленений: переживают кадр, с них начнётся следующий; h — подшаг, с.
    JointSolver(const JointSet& joints, const std::vector<Body>& bodies, StepArray<BodySolverData>& data,
                std::vector<std::vector<Real>>& memory, float h);

    // Сочленения с запертой точкой: те, что решаются вместе с касаниями, берёт точный решатель (ConeIslands).
    StepArray<PointLockRow>& pointLocks() { return m_points.rows(); }

    // После плана кадра: ползуны и приводы, которые взял точный решатель, уходят из его строк, прочие — из
    // pointLocks.
    void acceptPlan(const std::vector<Body>& bodies);

    // Позы сочленённых тел — начало кадра плюс сдвиг решателя (writeToBody), связи — заново по ним.
    void refreshPoses(const std::vector<Body>& bodies, const StepArray<BodyState>& states);
    // Один проход по всем сочленениям.
    void solve(StepArray<BodyState>& states, SolverPass pass, const SubstepSettings& step);
    // Импульсы — в память сочленений (тёплый старт следующего кадра), реакции за кадр из substeps подшагов — в
    // reactions (JointReaction).
    void finishFrame(const StepArray<BodyState>& states, std::vector<JointReaction>& reactions, int substeps);

private:
    void collectJointBodies();
    void build();
    void solveRows(StepArray<BodyState>& states, SolverPass pass, const SubstepSettings& step);

    const JointSet& m_joints;
    std::vector<std::vector<Real>>& m_memory;
    std::vector<size_t> m_otherJoints; // сочленения не с запертой точкой: их решают строки SoftJoint
    PointLockSolver m_points;
    std::vector<Body> m_posedBodies; // тела по позам решателя; после сдвига обновляются только сочленённые
    std::vector<int> m_jointBodies;  // тела сочленений из m_otherJoints, по возрастанию номеров
    std::vector<Bond> m_bonds;
    StepArray<SoftJoint> m_softJoints;
    StepArray<SolverBody> m_solverBodies; // скорости и инерция сочленённых тел в типах SoftJoint
};

} // namespace kp
