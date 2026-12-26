#pragma once
// Как основной шаг решает сочленения с запертой точкой — шаровое, шарнир, жёсткое. Сами сочленения (шарнир,
// ползун, трос и прочие) — открытые классы движка в joints/; здесь только их решение в подшагах ядром Box3D из
// revolute_joint.c и weld_joint.c на float: оси и плечи готовятся раз за кадр, ошибка в подшаге считается по
// сдвигу тел (deltaPosition и deltaRotation), без пересборки связей. Остальные сочленения решает JointSolver.

#include "dynamics/linkage/Linkage.hpp"
#include "dynamics/linkage/PointLockRow.hpp"
#include "dynamics/sequential_impulse/SubstepSettings.hpp"
#include "Softness.hpp"
#include "joints/JointReaction.hpp"
#include "joints/JointSet.hpp"
#include "memory/StepMemory.hpp"

#include <algorithm>

namespace kp {

// Мягкость связей сочленений в подшаге: жёсткость jointHz, но не выше четверти частоты подшагов.
inline Softness jointSoftness(const SubstepSettings& step) {
    return Softness::make(std::min(step.jointHz, 0.25f * step.inverseH), step.jointDamping, step.h);
}

class PointLockSolver {
public:
    // Готовит сочленения с запертой точкой, а номера прочих дописывает в otherJoints. memory — накопленные
    // импульсы по номерам сочленений; h — подшаг, с.
    PointLockSolver(const JointSet& joints, const std::vector<Body>& bodies, StepArray<BodySolverData>& data,
                    const std::vector<std::vector<Real>>& memory, std::vector<size_t>& otherJoints, float h);

    // Среди строк есть и ползуны с приводами (PointLockRow::isLine): их берёт только точный решатель, а не взял —
    // settleLines убирает их отсюда. Взятые она убирает из otherJoints.
    StepArray<PointLockRow>& rows() { return m_joints; }
    void settleLines(std::vector<size_t>& otherJoints);
    void warmStart(StepArray<BodyState>& states) const;
    // useBias — поправлять ошибку скоростью (проход PushOut); иначе только гасить скорость ошибки (проход Relax).
    void solve(StepArray<BodyState>& states, const SubstepSettings& step, bool useBias);
    // Импульсы — в память сочленений: тёплый старт следующего кадра.
    void store(std::vector<std::vector<Real>>& memory) const;
    // Реакции на тело a за кадр из substeps подшагов по позам states в конце кадра (JointReaction).
    void writeReactions(const StepArray<BodyState>& states, std::vector<JointReaction>& reactions, int substeps) const;
    // Тела сдвинулись: следующий проход пересчитает плечи и массы точек.
    void invalidatePose() { m_refresh = true; }

private:
    void addLines(const JointSet& joints, const std::vector<size_t>& otherJoints, const std::vector<Body>& bodies,
                  const StepArray<BodySolverData>& data, const std::vector<std::vector<Real>>& memory);
    // Инерция, плечи и массы точек — по позам подшага.
    void refreshPoses(const StepArray<BodyState>& states);
    // Обратная инерция тела по позе подшага: поворот считается раз на тело за пересчёт поз (у звена цепи два
    // сочленения).
    const Symmetric<float>& inertiaInPose(int body, const Symmetric<float>& start, Rotation<float> turn);
    // Тело, повернувшееся за кадр, отвечает на импульс в своих нынешних осях; неподвижное (инерция нуль) — нет.
    void refreshInertia(PointLockRow& joint, const BodyState& a, const BodyState& b);

    bool m_refresh = true;
    StepArray<PointLockRow> m_joints;
    StepArray<Linkage> m_linkages; // цепочки, которые решаются точно
    int m_poseCount = 0;                          // номер пересчёта поз
    StepArray<Symmetric<float>> m_rotatedInertia; // обратная инерция тел в осях мира по позе подшага, по номерам тел
    StepArray<int> m_rotatedAt;                   // в каком пересчёте она взята
};

} // namespace kp
