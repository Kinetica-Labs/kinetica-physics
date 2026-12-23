#pragma once
#include "ContactConstraint.h"
#include <joints/JointReaction.h>
#include <joints/JointSet.h>
#include <math/StepMemory.h>

namespace kp::boxstep {
// Сочленение с запертой точкой — шаровое, шарнир, жёсткое — в подшаге шага как Box3D (revolute_joint.c, weld_joint.c):
// оси и плечи готовятся раз за кадр, ошибка в подшаге — по сдвигу тел deltaPosition и deltaRotation, без пересборки связей.
struct PointJoint {
    int a{}, b{};
    size_t index{};
    TurnLock turns{};
    bool writeA{}, writeB{};
    float invMassA{}, invMassB{};                          // 1/кг
    Symmetric<float> inverseInertiaA, inverseInertiaB, angularMass; // в осях мира по позе подшага, 1/(кг·м²); angularMass = (IA⁻¹ + IB⁻¹)⁻¹
    Symmetric<float> startInertiaA, startInertiaB;                  // они же в начале кадра
    Rotation<float> frameA, frameB;
    F3 armA, armB, deltaCenter, perpY, perpZ; // плечи от центров тел, м; оси запертых поворотов шарнира
    // Плечи и масса точки по позе подшага: проходы до следующего сдвига тел (follow) берут их готовыми.
    F3 currentArmA, currentArmB;
    Symmetric<float> currentMass;
    F3 linear, angular;                       // импульсы, Н·с и Н·м·с; у шарнира angular.x, .y — вдоль perpY, perpZ
};

class PointJoints {
public:
    // Готовит сочленения с запертой точкой, номера прочих дописывает в rest.
    PointJoints(const JointSet& joints, const std::vector<Body>& bodies, const StepArray<BodySolverData>& data,
                const std::vector<std::vector<Real>>& memory, std::vector<size_t>& rest);
    void warmStart(StepArray<BodyState>& states) const;
    void solve(StepArray<BodyState>& states, const Step& step, bool useBias);
    // Импульсы — в память сочленений: тёплый старт следующего кадра.
    void store(std::vector<std::vector<Real>>& memory) const;
    // Реакции на тело a за кадр из n подшагов по позам states в конце кадра (JointReaction).
    void react(const StepArray<BodyState>& states, std::vector<JointReaction>& reactions, int n) const;
    // Тела сдвинулись: следующий проход пересчитает плечи и массы точек.
    void poseChanged() { m_refresh = true; }
    bool empty() const { return m_joints.empty(); }

private:
    // Обратная инерция тела по позе подшага: поворот считается раз на тело за пересчёт поз (у звена цепи два сочленения).
    const Symmetric<float>& inertiaOf(int body, const Symmetric<float>& start, Rotation<float> turn);

    bool m_refresh = true;
    StepArray<PointJoint> m_joints;
    int m_epoch = 0;                      // номер пересчёта поз
    StepArray<Symmetric<float>> m_turned; // обратная инерция тел в осях мира по позе подшага, по номерам тел
    StepArray<int> m_turnedAt;            // в каком пересчёте она взята
};
} // namespace kp::boxstep
